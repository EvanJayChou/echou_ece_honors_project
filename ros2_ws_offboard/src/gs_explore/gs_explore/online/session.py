"""The planning session: one stop-and-go cycle per call (design §4.4).

  1. keep the new frames that pass the shared keyframe rule; fold their depth into the 2D grid
  2. update the uncertainty backend with them:
       gaussmi  seed Gaussians, Trainer.step(iters_per_cycle), GauSS-MI reliability update
       proxy    per-voxel directional view counts (no PyTorch, no GPU)
  3. stop if the backend's "reliable" share passed done_fraction, or the mission budget is spent
  4. generate reachable candidates, score their information, pick the best score

The session never touches ROS: a Transport delivers frames and takes decisions. Only the
gaussmi backend imports PyTorch, so the proxy runs in the plain rover image.
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional

import numpy as np

from gs_explore.core.config import Config
from gs_explore.core.geometry import drop_depth_edges
from gs_explore.core.keyframes import KeyframeSelector, laplacian_variance
from gs_explore.core.occupancy import OccupancyGrid, integrate_depth
from gs_explore.core.proxy import ViewCountProxy
from gs_explore.core.runpkg import Intrinsics, resize_image
from gs_explore.core.viewpoints import (candidate_camera_poses, generate_candidates,
                                        robot_planar_pose, score_candidates)
from gs_explore.online.transport import CycleInput, Decision, Transport


@dataclass
class Keyframe:
    """A keyframe at the session's working resolution (camera.image_downscale)."""
    stamp_ns: int
    rgb: np.ndarray            # uint8 (h, w, 3) RGB
    depth_m: np.ndarray        # float32 (h, w)
    intrinsics: Intrinsics     # already scaled
    T_world_cam: np.ndarray

    @property
    def K(self) -> np.ndarray:
        return self.intrinsics.K()


def to_keyframes(frames, selector: KeyframeSelector, downscale: int,
                 depth_edge_rel: Optional[float] = None) -> List[Keyframe]:
    """The frames that pass the shared keyframe rule, at the working resolution (depth
    edges dropped when camera.depth_edge_rel is set, for every consumer alike)."""
    need_sharp = selector.needs_sharpness
    out = []
    for f in frames:
        s = laplacian_variance(f.rgb) if need_sharp else None
        if not selector.consider(f.T_world_cam, s):
            continue
        intr = f.intrinsics.scaled(downscale)
        depth = resize_image(f.depth_m, downscale, depth=True).astype(np.float32)
        if depth_edge_rel is not None:
            depth = drop_depth_edges(depth, depth_edge_rel)
        out.append(Keyframe(int(f.stamp_ns), resize_image(f.rgb, downscale), depth,
                            intr, np.asarray(f.T_world_cam, dtype=np.float64)))
    return out


class ProxyBackend:
    method = 'proxy'

    def __init__(self, cfg: Config):
        self.proxy = ViewCountProxy.from_cfg(cfg)
        self.keyframes = 0

    def add(self, kfs: List[Keyframe]) -> dict:
        for k in kfs:
            self.proxy.integrate(k.depth_m, k.K, k.T_world_cam)
        self.keyframes += len(kfs)
        return {}

    def done(self):
        return self.proxy.done()

    def information(self, cam_poses: np.ndarray, K: np.ndarray, w: int, h: int) -> np.ndarray:
        return self.proxy.information(cam_poses, K, w, h)

    @property
    def num_elements(self) -> int:
        return self.proxy.num_voxels

    def snapshot(self, out_dir: Path, cycle: int) -> None:
        self.proxy.save_npz(out_dir / f'proxy_cycle{cycle:03d}.npz')


class SplatBackend:
    """Incremental 3DGS (core/trainer.py) + GauSS-MI reliability (core/uncertainty.py)."""
    method = 'gaussmi'

    def __init__(self, cfg: Config, render_fn=None, generator=None):
        import torch
        from gs_explore.core.render import gsplat_render
        from gs_explore.core.trainer import Trainer
        from gs_explore.core.uncertainty import GaussMI

        self.torch = torch
        self.cfg = cfg
        render_fn = render_fn or gsplat_render
        self.trainer = Trainer(cfg, cfg.devices.train, render_fn, total_iters=None,
                               generator=generator)
        self.score_device = torch.device(cfg.devices.score or cfg.devices.train)
        self.gaussmi = GaussMI(cfg.uncertainty, render_fn, cfg.model.sh_degree, cfg.train.packed)

    def add(self, kfs: List[Keyframe]) -> dict:
        from gs_explore.core.trainer import make_view

        cfg = self.cfg
        views = [make_view(k.rgb, k.depth_m, k.intrinsics, k.T_world_cam, 1, self.trainer.device,
                           k.stamp_ns) for k in kfs]
        self.trainer.add_views(views)
        if not self.trainer.views:
            return {}
        st = self.trainer.step(cfg.train.iters_per_cycle, cfg.train.cycle_time_limit_s)
        for v in views:
            self.gaussmi.update(self.trainer.params, v)
        return {'iters': st.iters, 'loss': st.loss_mean, 'hit_time_limit': st.hit_time_limit}

    @property
    def keyframes(self) -> int:
        return len(self.trainer.views)

    def done(self):
        return self.gaussmi.done(self.trainer.params)

    def information(self, cam_poses: np.ndarray, K: np.ndarray, w: int, h: int) -> np.ndarray:
        torch = self.torch
        dev = self.score_device
        params = self.trainer.params
        if dev != self.trainer.device:
            params = {k: v.detach().to(dev) for k, v in params.items()}
        poses = torch.as_tensor(cam_poses, dtype=torch.float32, device=dev)
        Kt = torch.as_tensor(K, dtype=torch.float32, device=dev)
        b = self.cfg.planner.score_batch
        out = [self.gaussmi.information(params, poses[i:i + b], Kt, w, h)
               for i in range(0, len(poses), b)]
        return torch.cat(out).cpu().numpy()

    @property
    def num_elements(self) -> int:
        return self.trainer.num_gaussians

    def snapshot(self, out_dir: Path, cycle: int) -> None:
        from gs_explore.core.gaussians import save_ply
        save_ply(self.trainer.params, out_dir / f'map_cycle{cycle:03d}.ply')


def make_backend(cfg: Config, render_fn=None, generator=None):
    if cfg.uncertainty.method == 'proxy':
        return ProxyBackend(cfg)
    return SplatBackend(cfg, render_fn, generator)


class PlanningSession:
    def __init__(self, cfg: Config, T_base_cam: np.ndarray, render_fn=None,
                 out_dir: Optional[Path] = None, generator=None):
        if cfg.mode != 'online':
            raise ValueError('PlanningSession needs an online config')
        self.cfg = cfg
        self.T_base_cam = np.asarray(T_base_cam, dtype=np.float64)
        self.backend = make_backend(cfg, render_fn, generator)
        # gaussmi + log_proxy: score every candidate with the proxy too (design §4.7)
        self.shadow_proxy = (ProxyBackend(cfg) if cfg.uncertainty.log_proxy
                             and self.backend.method != 'proxy' else None)
        self.selector = KeyframeSelector.from_cfg(cfg.keyframes)
        self.grid: Optional[OccupancyGrid] = None
        self.goals: List[tuple] = []
        self.cycle = 0
        self.rng = np.random.default_rng(cfg.seed)
        self.out_dir = Path(out_dir) if out_dir else None
        self.newest_stamp = 0
        self.last_K: Optional[np.ndarray] = None
        self.last_size = (0, 0)

    def run(self, transport: Transport) -> List[Decision]:
        decisions, idle = [], 0
        try:
            while True:
                inp = transport.next_cycle()
                if inp is None:
                    break
                d = self.run_cycle(inp)
                transport.publish(d)
                decisions.append(d)
                if d.reason in ('done', 'budget'):
                    break
                idle = 0 if d.goal is not None else idle + 1
                if self.cfg.online and idle >= self.cfg.online.max_idle_cycles:
                    break
                m = self.cfg.mission
                if m.max_cycles is not None and self.cycle >= m.max_cycles:
                    break
        finally:
            transport.close()
        return decisions

    def _keyframes(self, inp: CycleInput) -> List[Keyframe]:
        c = self.cfg.camera
        out = to_keyframes(inp.frames, self.selector, c.image_downscale, c.depth_edge_rel)
        for k in out:
            self.newest_stamp = max(self.newest_stamp, k.stamp_ns)
            self.last_K, self.last_size = k.K, (k.intrinsics.width, k.intrinsics.height)
        return out

    def run_cycle(self, inp: CycleInput) -> Decision:
        cfg, timings = self.cfg, {}
        t0 = time.monotonic()
        self.cycle += 1
        x, y, base_z, _ = robot_planar_pose(inp.T_world_base)
        if self.grid is None:
            p = cfg.planner
            self.grid = OccupancyGrid(p.grid_resolution_m, p.grid_extent_m, (x, y))

        # 1: keyframes, grid
        kfs = self._keyframes(inp)
        for k in kfs:
            fz = (k.T_world_cam @ np.linalg.inv(self.T_base_cam))[2, 3]
            integrate_depth(self.grid, k.depth_m, k.K, k.T_world_cam, fz,
                            tuple(cfg.planner.obstacle_band_m), cfg.planner.depth_stride,
                            cfg.camera.depth_min_m, cfg.camera.depth_max_m)
        timings['ingest'] = time.monotonic() - t0

        def decision(reason, **kw) -> Decision:
            timings['total'] = time.monotonic() - t0
            return Decision(cycle=self.cycle, stamp_ns=inp.stamp_ns, goal=kw.pop('goal', None),
                            reason=reason, method=self.backend.method,
                            num_gaussians=self.backend.num_elements,
                            num_keyframes=self.backend.keyframes,
                            newest_keyframe_stamp_ns=self.newest_stamp, timings_s=timings, **kw)

        # 2: uncertainty backend
        t = time.monotonic()
        train = self.backend.add(kfs)
        if self.shadow_proxy is not None:
            self.shadow_proxy.add(kfs)
        timings['update'] = time.monotonic() - t
        if self.backend.keyframes == 0:
            return decision('no_candidates')
        raw, smooth, done = self.backend.done()
        common = dict(done_fraction=raw, done_fraction_smoothed=smooth, train=train)
        if self.out_dir and cfg.online and self.cycle % cfg.online.snapshot_every_cycles == 0:
            self.out_dir.mkdir(parents=True, exist_ok=True)
            self.backend.snapshot(self.out_dir, self.cycle)

        # 3: termination
        if done:
            return decision('done', **common)
        if inp.elapsed_s >= cfg.mission.time_budget_s:
            return decision('budget', **common)

        # 4: candidates
        t = time.monotonic()
        p = cfg.planner
        trav = self.grid.traversable(p.footprint_inflation_m)
        dist = self.grid.path_distances((x, y), trav)
        cands = generate_candidates(self.grid, trav, dist, p, [(x, y), *self.goals], self.rng)
        timings['candidates'] = time.monotonic() - t
        if not cands:
            return decision('no_candidates', **common)
        t = time.monotonic()
        poses = candidate_camera_poses(cands, base_z, self.T_base_cam)
        K, w, h = self._score_camera()
        info = self.backend.information(poses, K, w, h)
        timings['score'] = time.monotonic() - t
        if self.shadow_proxy is not None:
            t = time.monotonic()
            proxy_info = self.shadow_proxy.information(poses, K, w, h)
            timings['score_proxy'] = time.monotonic() - t
        elif self.backend.method == 'proxy':
            proxy_info = info
        else:
            proxy_info = np.full(len(cands), np.nan)
        scores = score_candidates(cands, info, p)
        order = np.argsort(-scores)
        best = cands[order[0]]
        self.goals.append((best.x, best.y))
        rows = [[c.x, c.y, c.yaw, c.path_m, float(i), float(s), float(q)]
                for c, i, s, q in zip(cands, info, scores, proxy_info)]
        return decision('goal', goal=(best.x, best.y, best.yaw), score=float(scores[order[0]]),
                        runner_up_score=float(scores[order[1]]) if len(order) > 1 else float('nan'),
                        num_candidates=len(cands), candidates=rows, **common)

    def _score_camera(self):
        """Candidate rendering camera: the working intrinsics / uncertainty.render_downscale."""
        ds = self.cfg.uncertainty.render_downscale
        w, h = self.last_size
        K = self.last_K.copy()
        K[0, 0] /= ds
        K[1, 1] /= ds
        K[:2, 2] = (K[:2, 2] + 0.5) / ds - 0.5          # same convention as Intrinsics.scaled
        return K, w // ds, h // ds
