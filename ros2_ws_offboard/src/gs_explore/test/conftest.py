"""Shared test fixtures: a synthetic room, camera trajectories, and a CPU stand-in for
gsplat (which needs CUDA even on its PyTorch reference path).

The stand-in renders with soft per-pixel Gaussian footprints and normalized weights.
It is NOT a faithful 3DGS rasterizer, but like gsplat its output is linear in the
per-Gaussian colors with weights that depend on geometry and opacity only, and it is
differentiable wrt means, scales, opacities, colors and viewmats. That is all the
trainer, pose refinement and GauSS-MI code paths rely on.

`fake_render_2dgs` is the same idea with gsplat.rasterization_2dgs's keyword signature
(strict: no catch-all, so an argument the real function lacks is an error) and its 7-tuple
return: per-pixel normals blended from each surfel's local z axis (differentiable wrt
quats), normals from the rendered depth, a distortion map (blending-weighted depth
spread) and the median depth, plus `gradient_2dgs` / `means2d` / `radii` in info for
gsplat's DefaultStrategy.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gs_explore.core.geometry import invert_pose, planar_pose  # noqa: E402
from gs_explore.core.runpkg import Intrinsics  # noqa: E402

CONFIG_DIR = Path(__file__).resolve().parents[1] / 'config'

# optical (x right, y down, z forward) -> REP-103 body (x forward, y left, z up)
R_LINK_FROM_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
ROOM = np.array([[-2.0, -1.5, 0.0], [2.0, 1.5, 2.5]])      # box interior, meters


def T_base_cam() -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R_LINK_FROM_OPTICAL
    T[:3, 3] = [0.15, 0.0, 0.25]
    return T


def T_base_lidar() -> np.ndarray:
    T = np.eye(4)
    T[:3, 3] = [0.1, 0.0, 0.2]
    return T


def small_intrinsics(w: int = 32, h: int = 24) -> Intrinsics:
    f = 0.8 * w
    return Intrinsics(w, h, f, f, (w - 1) / 2, (h - 1) / 2)


def trajectory(n: int = 12):
    """Base poses on an arc inside the room, yawing as they go."""
    out = []
    for i in range(n):
        a = 2 * math.pi * i / n
        out.append(planar_pose(0.8 * math.cos(a), 0.6 * math.sin(a), 0.0, a + math.pi / 2))
    return out


def render_room(T_world_cam: np.ndarray, intr: Intrinsics):
    """Ray-cast the textured box interior: (rgb uint8 HxWx3, depth float32 HxW meters)."""
    v, u = np.mgrid[0:intr.height, 0:intr.width]
    d_cam = np.stack([(u - intr.cx) / intr.fx, (v - intr.cy) / intr.fy, np.ones_like(u, float)], -1)
    d = d_cam @ T_world_cam[:3, :3].T
    o = T_world_cam[:3, 3]
    with np.errstate(divide='ignore', invalid='ignore'):
        t = np.where(d > 0, (ROOM[1] - o) / d, (ROOM[0] - o) / d)
    t = np.where(np.isfinite(t) & (t > 0), t, np.inf)
    axis = np.argmin(t, axis=-1)
    tmin = np.take_along_axis(t, axis[..., None], -1)[..., 0]
    hit = o + tmin[..., None] * d
    checker = (np.floor(hit[..., 0] * 4) + np.floor(hit[..., 1] * 4) + np.floor(hit[..., 2] * 4)) % 2
    base = np.array([[200, 60, 60], [60, 200, 60], [60, 60, 200]], dtype=float)[axis]
    rgb = np.clip(base * (0.6 + 0.4 * checker[..., None]), 0, 255).astype(np.uint8)
    depth = (tmin * d_cam[..., 2]).astype(np.float32)          # z-depth
    return rgb, depth


def fake_render(means, quats, scales, opacities, colors, viewmats, Ks, width, height,
                sh_degree=None, render_mode='RGB', packed=False, absgrad=False,
                backgrounds=None, **_):
    import torch

    C = viewmats.shape[0]
    pc = torch.einsum('cij,nj->cni', viewmats[:, :3, :3], means) + viewmats[:, None, :3, 3]
    z = pc[..., 2]
    front = (z > 0.05).float()
    zc = z.clamp_min(0.05)
    u = Ks[:, None, 0, 0] * pc[..., 0] / zc + Ks[:, None, 0, 2]
    v = Ks[:, None, 1, 1] * pc[..., 1] / zc + Ks[:, None, 1, 2]
    sig = (scales.mean(-1)[None] * Ks[:, None, 0, 0] / zc).clamp(0.7, 6.0)
    ys = torch.arange(height, dtype=means.dtype)[:, None]
    xs = torch.arange(width, dtype=means.dtype)[None, :]
    d2 = (xs[None, None] - u[..., None, None]) ** 2 + (ys[None, None] - v[..., None, None]) ** 2
    g = torch.exp(-0.5 * d2 / sig[..., None, None] ** 2) * (opacities[None] * front)[..., None, None]
    w = g / (1.0 + g.sum(1, keepdim=True))                     # (C, N, H, W), sums < 1
    if sh_degree is not None:
        col = (colors[:, 0, :] * 0.28209479177387814 + 0.5)[None].expand(C, -1, -1)
    else:
        col = colors if colors.dim() == 3 else colors[None].expand(C, -1, -1)
    out = torch.einsum('cnhw,cnd->chwd', w, col)
    alphas = w.sum(1)[..., None]
    if 'D' in render_mode:
        depth = torch.einsum('cnhw,cn->chw', w, zc) / alphas[..., 0].clamp_min(1e-6)
        out = torch.cat([out, depth[..., None]], -1)
    info = {'width': width, 'height': height, 'n_cameras': C}
    return out, alphas, info


def _quat_z_axis(quats):
    q = quats / quats.norm(dim=-1, keepdim=True)
    w, x, y, z = q.unbind(-1)
    import torch
    return torch.stack([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)], -1)


def _depth_normals(depth, viewmats, Ks):
    """gsplat.utils.depth_to_normal for (C, H, W, 1) z-depth: world-frame normals."""
    import torch
    import torch.nn.functional as F

    C, H, W, _ = depth.shape
    ys, xs = torch.meshgrid(torch.arange(H, dtype=depth.dtype), torch.arange(W, dtype=depth.dtype),
                            indexing='ij')
    x = (xs[None] - Ks[:, None, None, 0, 2]) / Ks[:, None, None, 0, 0]
    y = (ys[None] - Ks[:, None, None, 1, 2]) / Ks[:, None, None, 1, 1]
    pc = torch.stack([x, y, torch.ones_like(x)], -1) * depth
    c2w = torch.linalg.inv(viewmats)
    pts = torch.einsum('cij,chwj->chwi', c2w[:, :3, :3], pc) + c2w[:, None, None, :3, 3]
    dx = pts[:, 2:, 1:-1] - pts[:, :-2, 1:-1]
    dy = pts[:, 1:-1, 2:] - pts[:, 1:-1, :-2]
    n = F.normalize(torch.cross(dx, dy, dim=-1), dim=-1)
    return F.pad(n, (0, 0, 1, 1, 1, 1), value=0.0)


def fake_render_2dgs(means, quats, scales, opacities, colors, viewmats, Ks, width, height,
                     near_plane=0.01, far_plane=1e10, radius_clip=0.0, eps2d=0.3,
                     sh_degree=None, packed=False, tile_size=16, backgrounds=None,
                     render_mode='RGB', sparse_grad=False, absgrad=False, distloss=False,
                     depth_mode='expected'):
    import torch

    assert render_mode in ('RGB', 'D', 'ED', 'RGB+D', 'RGB+ED'), render_mode
    if distloss:
        assert render_mode in ('D', 'ED', 'RGB+D', 'RGB+ED'), 'distloss needs depth'
    C, N = viewmats.shape[0], means.shape[0]
    pc = torch.einsum('cij,nj->cni', viewmats[:, :3, :3], means) + viewmats[:, None, :3, 3]
    z = pc[..., 2]
    front = (z > 0.05).float()
    zc = z.clamp_min(0.05)
    densify = torch.zeros((C, N, 2), dtype=means.dtype, requires_grad=True)
    uv = torch.stack([Ks[:, None, 0, 0] * pc[..., 0] / zc + Ks[:, None, 0, 2],
                      Ks[:, None, 1, 1] * pc[..., 1] / zc + Ks[:, None, 1, 2]], -1) + densify
    sig = (scales[:, :2].mean(-1)[None] * Ks[:, None, 0, 0] / zc).clamp(0.7, 6.0)
    ys = torch.arange(height, dtype=means.dtype)[:, None]
    xs = torch.arange(width, dtype=means.dtype)[None, :]
    d2 = (xs[None, None] - uv[..., 0, None, None]) ** 2 + (ys[None, None] - uv[..., 1, None, None]) ** 2
    g = torch.exp(-0.5 * d2 / sig[..., None, None] ** 2) * (opacities[None] * front)[..., None, None]
    w = g / (1.0 + g.sum(1, keepdim=True))
    if sh_degree is not None:
        col = (colors[:, 0, :] * 0.28209479177387814 + 0.5)[None].expand(C, -1, -1)
    else:
        col = colors if colors.dim() == 3 else colors[None].expand(C, -1, -1)
    rgb = torch.einsum('cnhw,cnd->chwd', w, col)
    alphas = w.sum(1)[..., None]
    acc_depth = torch.einsum('cnhw,cn->chw', w, zc)[..., None]
    exp_depth = acc_depth / alphas.clamp_min(1e-10)
    normals = torch.einsum('cnhw,nd->chwd', w, _quat_z_axis(quats))
    spread = (zc[..., None, None] - exp_depth[..., 0][:, None]) ** 2          # (C, N, H, W)
    distort = (w * spread).sum(1)[..., None]
    median = exp_depth.detach()
    depth = exp_depth if 'ED' in render_mode else acc_depth
    if render_mode in ('RGB+D', 'RGB+ED'):
        out = torch.cat([rgb, depth], -1)
    elif render_mode in ('D', 'ED'):
        out = depth
    else:
        out = rgb
    nfd = (_depth_normals(depth, viewmats, Ks).squeeze(0)
           if render_mode in ('RGB+D', 'RGB+ED') else None)
    radii = (front[..., None] * 3).expand(C, N, 2).to(torch.int32)
    info = {'width': width, 'height': height, 'n_cameras': C, 'means2d': uv,
            'gradient_2dgs': densify, 'radii': radii, 'render_distort': distort,
            'camera_ids': None, 'gaussian_ids': None}          # None unless packed, as gsplat
    return out, alphas, normals, nfd, distort, median, info


@pytest.fixture
def intr():
    return small_intrinsics()


def scene_frames(n: int = 12, intr: Intrinsics = None):
    """[(T_world_cam, rgb, depth)] along the arc."""
    intr = intr or small_intrinsics()
    out = []
    for T_wb in trajectory(n):
        T = T_wb @ T_base_cam()
        rgb, depth = render_room(T, intr)
        out.append((T, rgb, depth))
    return out


__all__ = ['CONFIG_DIR', 'T_base_cam', 'T_base_lidar', 'small_intrinsics', 'trajectory',
           'render_room', 'fake_render', 'fake_render_2dgs', 'scene_frames', 'invert_pose', 'ROOM']
