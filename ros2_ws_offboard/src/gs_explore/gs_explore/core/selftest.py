"""GPU self-test (`gs-explore selftest`): does gsplat + our trainer work on this device,
and how fast is it?

A synthetic textured room is rendered by gsplat itself (RGB + expected depth) from
cameras on a circle; then a fresh model is seeded from those depth maps and trained
through the real Trainer with the config's strategy (MCMC/default densification run on
the GPU too). Passes if the loss drops by half and PSNR on the training views reaches a
floor. Prints iterations per second and peak GPU memory, which size the real budgets.

The config's model and training options run as configured (model.type 2dgs,
rasterize_mode antialiased, train.pose_opt, train.appearance); the synthetic ground truth
is always rendered with 3DGS (classic), whatever is being trained.
"""

from __future__ import annotations

import math
import time
from typing import Optional

import numpy as np
import torch

from gs_explore.core.config import Config
from gs_explore.core.geometry import invert_pose
from gs_explore.core.metrics import psnr
from gs_explore.core.render import RenderFn, gsplat_render
from gs_explore.core.runpkg import Intrinsics
from gs_explore.core.trainer import Trainer, make_view

# optical (x right, y down, z forward) -> body (x forward, y left, z up)
_R_BODY_FROM_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
_ROOM = np.array([[-2.0, -1.5, 0.0], [2.0, 1.5, 2.5]])


def _room_gaussians(n: int, rng: np.random.Generator):
    pts = rng.uniform(_ROOM[0], _ROOM[1], (n, 3))
    axis = rng.integers(0, 3, n)
    pts[np.arange(n), axis] = _ROOM[rng.integers(0, 2, n), axis]
    checker = (np.floor(pts * 4).sum(1) % 2)[:, None]
    base = np.array([[0.8, 0.25, 0.25], [0.25, 0.8, 0.25], [0.25, 0.25, 0.8]])[axis]
    return pts, base * (0.6 + 0.4 * checker)


def _camera(i: int, n: int) -> np.ndarray:
    a = 2 * math.pi * i / n
    c, s = math.cos(a + math.pi / 2), math.sin(a + math.pi / 2)
    T = np.eye(4)
    T[:3, :3] = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]) @ _R_BODY_FROM_OPTICAL
    T[:3, 3] = [0.8 * math.cos(a), 0.6 * math.sin(a), 0.4]
    return T


def run_selftest(cfg: Config, device: str, iters: int = 500, n_views: int = 12,
                 width: int = 160, height: int = 120, render_fn: Optional[RenderFn] = None,
                 psnr_floor: float = 18.0, n_gaussians: int = 60_000,
                 gt_render_fn: Optional[RenderFn] = None) -> dict:
    """render_fn: the config's model type's rasterizer for training (None = gsplat's);
    gt_render_fn: a 3DGS rasterizer for the ground truth (None = render_fn for a 3dgs
    config, else gsplat.rasterization)."""
    gt_render = gt_render_fn or (render_fn if cfg.model.type == '3dgs' else None) or gsplat_render
    dev = torch.device(device)
    rng = np.random.default_rng(0)
    pts, cols = _room_gaussians(n_gaussians, rng)
    f = 0.8 * width
    intr = Intrinsics(width, height, f, f, (width - 1) / 2, (height - 1) / 2)
    K = torch.tensor(intr.K(), dtype=torch.float32, device=dev)
    gt = dict(means=torch.tensor(pts, dtype=torch.float32, device=dev),
              quats=torch.tensor([[1.0, 0, 0, 0]], device=dev).repeat(len(pts), 1),
              scales=torch.full((len(pts), 3), 0.03, device=dev),
              opacities=torch.full((len(pts),), 0.95, device=dev),
              colors=torch.tensor(cols, dtype=torch.float32, device=dev))
    views = []
    with torch.no_grad():
        for i in range(n_views):
            T = _camera(i, n_views)
            vm = torch.tensor(invert_pose(T), dtype=torch.float32, device=dev)[None]
            out, _, _ = gt_render(**gt, viewmats=vm, Ks=K[None], width=width, height=height,
                                  sh_degree=None, render_mode='RGB+ED', packed=False)
            rgb = (out[0, ..., :3].clamp(0, 1) * 255).round().byte().cpu().numpy()
            depth = out[0, ..., 3].float().cpu().numpy()
            views.append(make_view(rgb, depth, intr, T, 1, dev))

    cfg.devices.train = device
    cfg.camera.depth_min_m, cfg.camera.depth_max_m = 0.05, 10.0
    trainer = Trainer(cfg, dev, render_fn, total_iters=iters,
                      generator=torch.Generator().manual_seed(0))
    trainer.add_views(views)
    if dev.type == 'cuda':
        torch.cuda.synchronize(dev)
        torch.cuda.reset_peak_memory_stats(dev)
    first = trainer.step(min(20, iters)).loss_mean
    t0 = time.monotonic()
    rest = max(iters - 20, 1)
    last = trainer.step(rest).loss_mean
    if dev.type == 'cuda':
        torch.cuda.synchronize(dev)
    secs = time.monotonic() - t0
    with torch.no_grad():
        scores = []
        for v in views:
            out, _, _ = trainer.render(v.viewmat[None], v.K[None], v.width, v.height)
            scores.append(psnr(out[0, ..., :3], v.rgb.float() / 255.0))
    result = {
        'device': torch.cuda.get_device_name(dev) if dev.type == 'cuda' else str(dev),
        'torch': torch.__version__, 'cuda': torch.version.cuda,
        'strategy': cfg.strategy.type, 'model': cfg.model.type,
        'rasterize_mode': cfg.model.rasterize_mode, 'pose_opt': cfg.train.pose_opt,
        'appearance': cfg.train.appearance, 'resolution': f'{width}x{height}',
        'iters': trainer.step_count, 'iters_per_s': rest / secs,
        'num_gaussians': trainer.num_gaussians,
        'peak_gpu_mem_mb': (torch.cuda.max_memory_allocated(dev) / 2 ** 20
                            if dev.type == 'cuda' else None),
        'loss_first': first, 'loss_last': last, 'psnr_mean': float(np.mean(scores)),
    }
    try:
        import gsplat
        result['gsplat'] = gsplat.__version__
    except ImportError:
        result['gsplat'] = None
    result['passed'] = bool(last < 0.5 * first and result['psnr_mean'] >= psnr_floor)
    return result
