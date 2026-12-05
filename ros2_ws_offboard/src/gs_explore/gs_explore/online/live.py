"""Live mapping while you drive: the onboard splat with nothing else (no planner, no goals).

For checking the 3DGS pipeline on the rover before closing the loop. It uses exactly the
planner's mapper (SplatBackend: same keyframe rule, resolution, Gaussian cap, training and
GauSS-MI update as onboard.yaml), so what you see here is what the planner would plan on.

  ingest(frames)   new keyframes -> seed Gaussians, train iters_per_cycle, update reliability
  refine(n)        keep training on the keyframes so far (call while no new frames arrive)
  panel()          [camera | splat render | GauSS-MI uncertainty] at the newest keyframe
  cloud()          Gaussian centers + colors, for RViz
"""

from __future__ import annotations

import math
import time
from pathlib import Path
from typing import Optional, Tuple

import numpy as np

from gs_explore.core.config import Config
from gs_explore.core.keyframes import KeyframeSelector
from gs_explore.online.session import Keyframe, SplatBackend, to_keyframes

# Uncertainty image scale: an unobserved Gaussian (P = 0.5 on every channel) contributes
# about 0.7-1.0 per pixel, so 1.0 = "nothing learned here"; darker = more reliable.
INFO_VMAX = 1.0


class LiveMapper:
    def __init__(self, cfg: Config, render_fn=None, generator=None):
        if cfg.uncertainty is None or cfg.uncertainty.method != 'gaussmi':
            raise ValueError('live mapping needs an online config with uncertainty.method gaussmi')
        self.cfg = cfg
        self.backend = SplatBackend(cfg, render_fn, generator)
        self.selector = KeyframeSelector.from_cfg(cfg.keyframes)
        self.last: Optional[Keyframe] = None
        self.frames_seen = 0
        self.last_train: dict = {}
        self.t_start = time.monotonic()
        self.train_seconds = 0.0

    @property
    def trainer(self):
        return self.backend.trainer

    def ingest(self, frames) -> int:
        """Returns how many of the frames became keyframes."""
        self.frames_seen += len(frames)
        c = self.cfg.camera
        kfs = to_keyframes(frames, self.selector, c.image_downscale, c.depth_edge_rel)
        if not kfs:
            return 0
        t = time.monotonic()
        self.last_train = self.backend.add(kfs)
        self.train_seconds += time.monotonic() - t
        self.last = kfs[-1]
        return len(kfs)

    def refine(self, iters: int) -> None:
        if self.backend.keyframes == 0:
            return
        t = time.monotonic()
        st = self.trainer.step(iters, self.cfg.train.cycle_time_limit_s)
        self.train_seconds += time.monotonic() - t
        self.last_train = {'iters': st.iters, 'loss': st.loss_mean, 'refine': True}

    def panel(self) -> Tuple[Optional[np.ndarray], Optional[float]]:
        """(uint8 RGB image [camera | render | uncertainty], PSNR of the render) or (None, None)."""
        import torch

        from gs_explore.core.metrics import psnr
        from gs_explore.core.runpkg import _cv2

        if self.last is None or self.backend.keyframes == 0:
            return None, None
        k, dev = self.last, self.trainer.device
        w, h = k.intrinsics.width, k.intrinsics.height
        T = torch.as_tensor(k.T_world_cam, dtype=torch.float32, device=dev)
        K = torch.as_tensor(k.K, dtype=torch.float32, device=dev)
        with torch.no_grad():
            out, _, _ = self.trainer.render(torch.linalg.inv(T)[None], K[None], w, h)
            render = out[0, ..., :3].clamp(0, 1)
            gt = torch.as_tensor(k.rgb, device=dev).float() / 255.0
            score = psnr(render, gt)
            info = self.backend.gaussmi.information_image(self.trainer.params, T[None], K, w, h)[0]
        render_u8 = (render.cpu().numpy() * 255).round().astype(np.uint8)
        info_u8 = (np.clip(info.cpu().numpy() / INFO_VMAX, 0, 1) * 255).astype(np.uint8)
        cv2 = _cv2()
        heat = cv2.applyColorMap(info_u8, cv2.COLORMAP_INFERNO)[:, :, ::-1]   # BGR -> RGB
        return np.concatenate([k.rgb, render_u8, heat], axis=1), score

    def cloud(self, max_points: int = 50000, min_opacity: float = 0.3,
              seed: int = 0) -> Tuple[np.ndarray, np.ndarray]:
        """(N, 3) float32 centers, (N, 3) uint8 colors of reasonably opaque Gaussians."""
        import torch

        from gs_explore.core.gaussians import sh0_to_rgb

        p = self.trainer.params
        if p['means'].shape[0] == 0:
            return np.zeros((0, 3), np.float32), np.zeros((0, 3), np.uint8)
        with torch.no_grad():
            keep = torch.sigmoid(p['opacities']) >= min_opacity
            xyz = p['means'][keep].cpu().numpy().astype(np.float32)
            rgb = sh0_to_rgb(p['sh0'][keep][:, 0, :]).clamp(0, 1).cpu().numpy()
        if len(xyz) > max_points:
            pick = np.random.default_rng(seed).choice(len(xyz), max_points, replace=False)
            xyz, rgb = xyz[pick], rgb[pick]
        return xyz, (rgb * 255).round().astype(np.uint8)

    def status(self) -> dict:
        tr = self.last_train
        return {
            'keyframes': self.backend.keyframes,
            'frames_seen': self.frames_seen,
            'gaussians': self.backend.num_elements,
            'step': self.trainer.step_count,
            'loss': None if tr.get('loss') is None or not math.isfinite(tr['loss']) else round(tr['loss'], 5),
            'hit_time_limit': bool(tr.get('hit_time_limit', False)),
            **self.trainer.seed_stats,   # seeded / masked_out / pruned / dropped_at_cap (> 0: cap too small)
            'train_s_total': round(self.train_seconds, 1),
            'uptime_s': round(time.monotonic() - self.t_start, 1),
        }

    def save(self, path: Path) -> Optional[Path]:
        if self.backend.keyframes == 0:
            return None
        from gs_explore.core.gaussians import save_ply
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_name(path.name + '.tmp')
        save_ply(self.trainer.params, tmp)
        tmp.replace(path)
        write_cameras(self.trainer.views, path.parent / 'cameras.json')
        return path


def write_cameras(views, path: Path, poses=None) -> None:
    """Keyframe cameras next to a splat, for the viewer's "go to keyframe" (OpenCV
    camera-to-world, pinhole K at the training resolution). `poses` replaces the views'
    own T_world_cam (e.g. Trainer.train_poses() after train.pose_opt)."""
    import json

    poses = [v.T_np for v in views] if poses is None else poses
    cams = [{'stamp_ns': int(v.stamp_ns), 'width': int(v.width), 'height': int(v.height),
             'K': np.asarray(v.K_np).tolist(), 'T_world_cam': np.asarray(T).tolist()}
            for v, T in zip(views, poses)]
    path = Path(path)
    tmp = path.with_name(path.name + '.tmp')
    tmp.write_text(json.dumps(cams))
    tmp.replace(path)

