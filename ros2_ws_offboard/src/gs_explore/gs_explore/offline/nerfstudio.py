"""Nerfstudio splatfacto as a reference reconstructor, scored with OUR metrics.

  export-ns   run package -> a Nerfstudio dataset (transforms.json, images, depth, initial
              points): the same keyframes, the same train / held-out split and the same
              resolution as `gs-explore train` with the same config
  eval-splat  any standard 3DGS .ply (e.g. splatfacto's `ns-export gaussian-splat`) ->
              back into the run's world frame (glim_map), rendered with gsplat at the
              held-out keyframes, PSNR / SSIM (/ LPIPS): metrics.json comparable 1:1 with
              `gs-explore train`'s

What this answers: is our trainer (core/trainer.py) or the capture the limit? Same data,
same held-out frames, same renderer and metrics; only the training differs. For the
benchmark it is a second reconstructor: every arm through the same one, same settings.

Frames. Nerfstudio wants OpenGL camera-to-world matrices (x right, y up, z back); ours are
OpenCV (x right, y down, z forward), so each pose is right-multiplied by diag(1,-1,-1,1).
Its data parser then normalizes the world: x' = scale * (R x + t), saved as
dataparser_transforms.json next to the trained model's config.yml. eval-splat undoes that.
A rotation would also rotate the view-dependent (SH) colors, so the dataset is meant to
be trained with --orientation-method none (R = I); eval-splat refuses anything else.
"""

from __future__ import annotations

import json
import logging
import shlex
from pathlib import Path
from typing import List, Optional

import numpy as np

from gs_explore.core.config import Config
from gs_explore.core.geometry import backproject_depth, drop_depth_edges
from gs_explore.core.keyframes import KeyframeSelector, laplacian_variance, select_keyframes
from gs_explore.core.runpkg import RunPackage, _cv2, resize_image

log = logging.getLogger(__name__)

CV_TO_GL = np.diag([1.0, -1.0, -1.0, 1.0])
NERFSTUDIO_VERSION = '1.1.5'


def keyframe_split(cfg: Config, run: RunPackage, holdout_every: int):
    """(train, test) frame indices exactly as `gs-explore train` picks them."""
    from gs_explore.offline.train_splat import split_holdout

    sel = KeyframeSelector.from_cfg(cfg.keyframes)
    sharp = ([laplacian_variance(run.load_rgb(i)) for i in range(len(run.frames))]
             if sel.needs_sharpness else None)
    return split_holdout(select_keyframes(run.poses(), sel, sharp), holdout_every)


def _write_colored_ply(path: Path, pts: np.ndarray, rgb: np.ndarray) -> None:
    n = len(pts)
    data = np.empty(n, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                              ('red', 'u1'), ('green', 'u1'), ('blue', 'u1')])
    data['x'], data['y'], data['z'] = pts[:, 0], pts[:, 1], pts[:, 2]
    data['red'], data['green'], data['blue'] = rgb[:, 0], rgb[:, 1], rgb[:, 2]
    header = ['ply', 'format binary_little_endian 1.0', f'element vertex {n}',
              'property float x', 'property float y', 'property float z',
              'property uchar red', 'property uchar green', 'property uchar blue', 'end_header']
    with open(path, 'wb') as fh:
        fh.write(('\n'.join(header) + '\n').encode('ascii'))
        fh.write(data.tobytes())


def export_nerfstudio(cfg: Config, run_dir: Path, out_dir: Path, holdout_every: int = 8,
                      init_voxel_m: float = 0.02, max_init_points: int = 300_000) -> Path:
    """Write the Nerfstudio dataset; returns out_dir. Refuses a non-empty out_dir."""
    cv2 = _cv2()
    run = RunPackage(run_dir)
    out = Path(out_dir)
    if out.exists() and any(out.iterdir()):
        raise FileExistsError(f'{out} is not empty')
    (out / 'images').mkdir(parents=True, exist_ok=True)
    (out / 'depth').mkdir(exist_ok=True)

    train_idx, test_idx = keyframe_split(cfg, run, holdout_every)
    if not train_idx or not test_idx:
        raise ValueError(f'{run.run_id}: need train and held-out keyframes '
                         f'(got {len(train_idx)} / {len(test_idx)})')
    ds, c = cfg.camera.image_downscale, cfg.camera
    intr = run.intrinsics.scaled(ds)
    test_set = set(test_idx)
    frames, pts, cols = [], [], []
    for i in sorted(train_idx + test_idx):
        split = 'eval' if i in test_set else 'train'      # Nerfstudio --eval-mode filename
        rgb = resize_image(run.load_rgb(i), ds)
        depth = resize_image(run.load_depth_m(i), ds, depth=True).astype(np.float32)
        if c.depth_edge_rel is not None:
            depth = drop_depth_edges(depth, c.depth_edge_rel)
        name = f'{split}_{i:06d}.png'
        cv2.imwrite(str(out / 'images' / name), rgb[:, :, ::-1])
        cv2.imwrite(str(out / 'depth' / name), np.round(depth * 1000).clip(0, 65535).astype(np.uint16))
        T = run.frames[i].T_world_cam
        frames.append({'file_path': f'images/{name}', 'depth_file_path': f'depth/{name}',
                       'transform_matrix': (T @ CV_TO_GL).tolist()})
        if split == 'train':                              # initial points: training views only
            p, v, u, _ = backproject_depth(depth, intr.K(), T, cfg.model.init.pixel_stride,
                                           c.depth_min_m, c.depth_max_m)
            pts.append(p)
            cols.append(rgb[v, u])
    pts, cols = np.concatenate(pts), np.concatenate(cols)
    keep = _voxel_keep(pts, init_voxel_m)
    pts, cols = pts[keep], cols[keep]
    if len(pts) > max_init_points:
        pick = np.sort(np.random.default_rng(0).choice(len(pts), max_init_points, replace=False))
        pts, cols = pts[pick], cols[pick]
    _write_colored_ply(out / 'init_points.ply', pts, cols)

    meta = {
        'camera_model': 'OPENCV',
        'fl_x': intr.fx, 'fl_y': intr.fy, 'cx': intr.cx, 'cy': intr.cy,
        'w': intr.width, 'h': intr.height, 'k1': 0.0, 'k2': 0.0, 'p1': 0.0, 'p2': 0.0,
        'depth_unit_scale_factor': 0.001,
        'ply_file_path': 'init_points.ply',
        'frames': frames,
    }
    (out / 'transforms.json').write_text(json.dumps(meta, indent=1))
    (out / 'split.json').write_text(json.dumps({
        'run_id': run.run_id, 'config_sha256': cfg.sha256, 'image_downscale': ds,
        'holdout_every': holdout_every, 'train': train_idx, 'eval': test_idx,
        'num_init_points': int(len(pts)),
    }, indent=1))
    (out / 'run_splatfacto.sh').write_text(splatfacto_script(out.name))
    (out / 'run_splatfacto.sh').chmod(0o755)
    log.info('%s: %d train + %d held-out frames at %dx%d, %d initial points -> %s',
             run.run_id, len(train_idx), len(test_idx), intr.width, intr.height, len(pts), out)
    return out


def _voxel_keep(pts: np.ndarray, voxel: float) -> np.ndarray:
    """Indices of one point per voxel (the first), so colors stay attached."""
    keys = np.floor(pts / voxel).astype(np.int64)
    _, first = np.unique(keys, axis=0, return_index=True)
    return np.sort(first)


def splatfacto_script(name: str, iters: int = 30000) -> str:
    """The commands to run on a CUDA machine with Nerfstudio installed, from inside the folder."""
    q = shlex.quote
    return f"""#!/usr/bin/env bash
# Train Nerfstudio splatfacto on this dataset and export the splat. Run from this folder on
# a CUDA machine with nerfstudio {NERFSTUDIO_VERSION} (pip install nerfstudio=={NERFSTUDIO_VERSION}, or its
# Docker image). Then copy splatfacto/ back and score it with OUR metrics:
#   python -m gs_explore eval-splat --config <the export's config> --run runs/<run> \\
#       --dataset <this folder> --splat <this folder>/splatfacto/splat.ply \\
#       --ns-transforms <this folder>/splatfacto/dataparser_transforms.json --out <dir>
set -euo pipefail
cd "$(dirname "$0")"
# --orientation-method none: keep the world's axes (eval-splat needs it; SH colors would rotate)
# --eval-mode filename: images named eval_* are held out, exactly as in gs-explore train
ns-train splatfacto --data . --output-dir outputs --experiment-name {q(name)} \\
    --max-num-iterations {iters} --viewer.quit-on-train-completion True \\
    nerfstudio-data --eval-mode filename --orientation-method none --center-method poses \\
    --auto-scale-poses True --downscale-factor 1
CFG=$(ls -t outputs/{q(name)}/splatfacto/*/config.yml | head -1)
ns-eval --load-config "$CFG" --output-path splatfacto_ns_eval.json   # Nerfstudio's own numbers
mkdir -p splatfacto
ns-export gaussian-splat --load-config "$CFG" --output-dir splatfacto
cp "$(dirname "$CFG")/dataparser_transforms.json" splatfacto/
echo "done: splatfacto/splat.ply + splatfacto/dataparser_transforms.json"
"""


# ── scoring an external splat ─────────────────────────────────────────────────

def load_ns_transform(path: Path):
    """(R 3x3, t 3, scale) of Nerfstudio's x' = scale * (R x + t)."""
    d = json.loads(Path(path).read_text())
    T = np.asarray(d['transform'], dtype=np.float64)
    return T[:3, :3], T[:3, 3], float(d['scale'])


def to_world(params, R: np.ndarray, t: np.ndarray, scale: float) -> None:
    """In place: Gaussians from Nerfstudio's normalized frame back to the run's world frame."""
    import torch

    if not np.allclose(R, np.eye(3), atol=1e-6):
        raise ValueError('the Nerfstudio transform rotates the world: retrain with '
                         '--orientation-method none (view-dependent colors would be wrong)')
    with torch.no_grad():
        m = params['means']
        tt = torch.as_tensor(t, dtype=m.dtype, device=m.device)
        m.data.copy_(m.data / scale - tt)
        params['scales'].data.add_(-float(np.log(scale)))


def eval_splat(cfg: Config, run_dir: Path, dataset_dir: Path, splat_ply: Path, out_dir: Path,
               ns_transforms: Optional[Path] = None, device: Optional[str] = None,
               render_fn=None, lpips: bool = False) -> dict:
    """Score a splat on the export's held-out frames, like `gs-explore train` does."""
    import torch

    from gs_explore.core.gaussians import activated, load_ply, save_ply
    from gs_explore.core.metrics import psnr, ssim
    from gs_explore.core.render import gsplat_render
    from gs_explore.core.trainer import views_from_package
    from gs_explore.online.live import write_cameras

    device = device or cfg.devices.train
    render_fn = render_fn or gsplat_render
    run = RunPackage(run_dir)
    split = json.loads((Path(dataset_dir) / 'split.json').read_text())
    if split['run_id'] != run.run_id:
        raise ValueError(f'the dataset is from {split["run_id"]}, not {run.run_id}')
    if split['image_downscale'] != cfg.camera.image_downscale:
        raise ValueError('the config\'s image_downscale differs from the export\'s')
    test_idx: List[int] = split['eval']

    params = load_ply(Path(splat_ply), device)
    if ns_transforms is not None:
        to_world(params, *load_ns_transform(ns_transforms))
    k = params['shN'].shape[1] + 1
    sh_degree = int(round(np.sqrt(k))) - 1
    out = Path(out_dir)
    (out / 'renders').mkdir(parents=True, exist_ok=True)
    save_ply(params, out / 'point_cloud.ply')            # in the world frame: view_splat.sh works
    views = views_from_package(run, test_idx, cfg, device)
    write_cameras(views_from_package(run, split['train'], cfg, device), out / 'cameras.json')

    lp = None
    if lpips:
        from gs_explore.core.metrics import Lpips
        lp = Lpips(cfg.eval.lpips_net if cfg.eval else 'alex', device)
    cv2 = _cv2()
    rows = []
    a = activated(params)
    with torch.no_grad():
        for i, v in zip(test_idx, views):
            img, _, _ = render_fn(means=a['means'], quats=a['quats'], scales=a['scales'],
                                  opacities=a['opacities'], colors=a['colors'],
                                  viewmats=v.viewmat[None], Ks=v.K[None], width=v.width,
                                  height=v.height, sh_degree=sh_degree, render_mode='RGB')
            img, gt = img[0, ..., :3].clamp(0, 1), v.rgb.float() / 255.0
            row = {'frame_idx': i, 'psnr': psnr(img, gt), 'ssim': float(ssim(img, gt))}
            if lp is not None:
                row['lpips'] = lp(img, gt)
            rows.append(row)
            pair = torch.cat([gt, img], dim=1).cpu().numpy()
            cv2.imwrite(str(out / 'renders' / f'{i:06d}.png'),
                        (pair[:, :, ::-1] * 255).round().astype(np.uint8))
    mean = lambda key: (float(np.mean([r[key] for r in rows if np.isfinite(r[key])]))  # noqa: E731
                        if rows and key in rows[0] else None)
    metrics = {
        'run_id': run.run_id, 'splat': str(splat_ply), 'config_sha256': cfg.sha256,
        'num_gaussians': int(params['means'].shape[0]), 'sh_degree': sh_degree,
        'num_test_views': len(rows), 'psnr_mean': mean('psnr'), 'ssim_mean': mean('ssim'),
        'lpips_mean': mean('lpips'), 'per_view': rows,
        'note': 'same held-out keyframes, renderer and metrics as gs-explore train with this '
                'config; compare psnr_mean/ssim_mean directly',
    }
    (out / 'metrics.json').write_text(json.dumps(metrics, indent=2))
    return metrics
