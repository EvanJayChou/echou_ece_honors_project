"""Losses and evaluation metrics (design §7.3).

Images are float tensors in [0, 1], shaped (H, W, 3) unless noted. Coverage works on
numpy point sets in one world frame.
"""

from __future__ import annotations

import math
from typing import Optional, Sequence

import numpy as np
import torch
import torch.nn.functional as F


def _gaussian_window(size: int, sigma: float, channels: int, device, dtype) -> torch.Tensor:
    x = torch.arange(size, device=device, dtype=dtype) - (size - 1) / 2.0
    g = torch.exp(-(x ** 2) / (2 * sigma ** 2))
    g = g / g.sum()
    w = (g[:, None] * g[None, :])[None, None]
    return w.expand(channels, 1, size, size).contiguous()


def ssim(img: torch.Tensor, ref: torch.Tensor, window: int = 11, sigma: float = 1.5) -> torch.Tensor:
    """Mean SSIM of two (H, W, C) images (Wang et al. 2004, Gaussian window, valid conv)."""
    x = img.permute(2, 0, 1)[None]
    y = ref.permute(2, 0, 1)[None]
    c = x.shape[1]
    w = _gaussian_window(window, sigma, c, x.device, x.dtype)
    mu_x = F.conv2d(x, w, groups=c)
    mu_y = F.conv2d(y, w, groups=c)
    sxx = F.conv2d(x * x, w, groups=c) - mu_x ** 2
    syy = F.conv2d(y * y, w, groups=c) - mu_y ** 2
    sxy = F.conv2d(x * y, w, groups=c) - mu_x * mu_y
    c1, c2 = 0.01 ** 2, 0.03 ** 2
    num = (2 * mu_x * mu_y + c1) * (2 * sxy + c2)
    den = (mu_x ** 2 + mu_y ** 2 + c1) * (sxx + syy + c2)
    return (num / den).mean()


def fit_affine_color(img: torch.Tensor, ref: torch.Tensor, num_iters: int = 5,
                     eps: float = 0.5 / 255) -> torch.Tensor:
    """`img` (H, W, 3) through the 3x3 + bias colour transform that best maps it to `ref`
    (least squares), clipped to [0, 1]: held-out views scored without the camera's
    exposure / white balance, which no model can predict for an unseen image.

    gsplat's examples/lib_bilagrid.py color_correct, restricted to the affine transform the
    trainer learns per view (train.appearance affine; no quadratic terms): pixels clipped in
    either image are ignored, and the fit is repeated as the clipped set changes."""
    x = img.reshape(-1, 3).double()
    y = ref.reshape(-1, 3).double()

    def unclipped(z):
        return (z >= eps) & (z <= 1 - eps)

    mask0 = unclipped(x)
    for _ in range(num_iters):
        a = torch.cat([x, torch.ones_like(x[:, :1])], 1)          # (P, 4)
        cols = []
        for c in range(3):
            m = (mask0[:, c] & unclipped(x[:, c]) & unclipped(y[:, c])).double()[:, None]
            am = a * m
            ata = am.T @ a + 1e-9 * torch.eye(4, dtype=a.dtype, device=a.device)
            cols.append(torch.linalg.solve(ata, am.T @ y[:, c:c + 1]))
        x = (a @ torch.cat(cols, 1)).clamp(0, 1)
    return x.reshape(img.shape).to(img.dtype)


def psnr(img: torch.Tensor, ref: torch.Tensor) -> float:
    mse = torch.mean((img.clamp(0, 1) - ref) ** 2).item()
    return float('inf') if mse == 0 else 10.0 * math.log10(1.0 / mse)


class Lpips:
    """LPIPS (Zhang et al. 2018) via the `lpips` package; AlexNet by convention."""

    def __init__(self, net: str, device):
        try:
            import lpips
        except ImportError as exc:  # pragma: no cover
            raise ImportError('LPIPS needs `pip install lpips`') from exc
        self.model = lpips.LPIPS(net=net, verbose=False).to(device).eval()
        for p in self.model.parameters():
            p.requires_grad_(False)

    @torch.no_grad()
    def __call__(self, img: torch.Tensor, ref: torch.Tensor) -> float:
        to = lambda t: t.clamp(0, 1).permute(2, 0, 1)[None] * 2 - 1  # noqa: E731
        return float(self.model(to(img), to(ref)).item())


# ── Coverage ──────────────────────────────────────────────────────────────────

def voxel_keys(pts: np.ndarray, voxel: float) -> np.ndarray:
    """Unique int64 voxel keys of (N, 3) points, packed into one int64 each."""
    if len(pts) == 0:
        return np.zeros(0, dtype=np.int64)
    ijk = np.floor(pts / voxel).astype(np.int64) + (1 << 20)
    if np.any(ijk < 0) or np.any(ijk >= (1 << 21)):
        raise ValueError('points too far from the origin for voxel packing')
    return np.unique((ijk[:, 0] << 42) | (ijk[:, 1] << 21) | ijk[:, 2])


def crop_to_bounds(pts: np.ndarray, bounds: Optional[Sequence[float]]) -> np.ndarray:
    if bounds is None or len(pts) == 0:
        return pts
    lo, hi = np.asarray(bounds[:3]), np.asarray(bounds[3:])
    return pts[np.all((pts >= lo) & (pts <= hi), axis=1)]


class ObservedCoverage:
    """Fraction of reference voxels that training depth has landed in, over time."""

    def __init__(self, reference_pts: np.ndarray, voxel: float):
        self.voxel = voxel
        self.ref = voxel_keys(reference_pts, voxel)
        self.seen = np.zeros(0, dtype=np.int64)

    def add(self, pts: np.ndarray) -> float:
        keys = voxel_keys(pts, self.voxel)
        hit = keys[np.isin(keys, self.ref)]
        self.seen = np.union1d(self.seen, hit)
        return self.fraction

    @property
    def fraction(self) -> float:
        return float(len(self.seen)) / max(len(self.ref), 1)


def reconstruction_completeness(reference_pts: np.ndarray, gaussian_means: np.ndarray,
                                opacities: np.ndarray, voxel: float, surface_dist: float,
                                min_opacity: float) -> float:
    """Share of reference voxels within surface_dist of a sufficiently opaque Gaussian."""
    from scipy.spatial import cKDTree

    from gs_explore.core.runpkg import voxel_downsample

    ref = voxel_downsample(reference_pts, voxel)
    g = gaussian_means[opacities >= min_opacity]
    if len(ref) == 0:
        return 0.0
    if len(g) == 0:
        return 0.0
    d, _ = cKDTree(g).query(ref, k=1, distance_upper_bound=surface_dist)
    return float(np.mean(np.isfinite(d)))


def auc(times: Sequence[float], values: Sequence[float], horizon: float) -> float:
    """Normalized area under a step curve on [0, horizon] (1.0 = full coverage at t=0)."""
    t = np.asarray(times, dtype=np.float64)
    v = np.asarray(values, dtype=np.float64)
    if len(t) == 0 or horizon <= 0:
        return 0.0
    order = np.argsort(t)
    t, v = np.clip(t[order], 0, horizon), v[order]
    edges = np.append(t, horizon)
    return float(np.sum(v * np.diff(edges)) / horizon)


# ── Geometry against the LiDAR map (eval-map) ─────────────────────────────────

def geometry_metrics(pred: np.ndarray, ref: np.ndarray,
                     thresholds: Sequence[float] = (0.05, 0.10)) -> dict:
    """Point-set geometry of `pred` (e.g. opaque Gaussian means) against `ref` (LiDAR), in m.

    accuracy      mean distance pred -> nearest ref   (low = nothing off the surfaces)
    completeness  mean distance ref -> nearest pred   (low = every surface reconstructed)
    chamfer       (accuracy + completeness) / 2
    precision@t   share of pred within t of ref; recall@t share of ref within t of pred;
    fscore@t      their harmonic mean. Thresholds in meters, keys in cm (e.g. fscore_5cm).
    """
    from scipy.spatial import cKDTree

    pred = np.asarray(pred, dtype=np.float64).reshape(-1, 3)
    ref = np.asarray(ref, dtype=np.float64).reshape(-1, 3)
    out = {'num_pred': int(len(pred)), 'num_ref': int(len(ref))}
    if len(pred) == 0 or len(ref) == 0:
        return {**out, 'accuracy_m': None, 'completeness_m': None, 'chamfer_m': None,
                **{f'{k}_{round(t * 100)}cm': None for t in thresholds
                   for k in ('precision', 'recall', 'fscore')}}
    d_pr, _ = cKDTree(ref).query(pred, k=1)
    d_rp, _ = cKDTree(pred).query(ref, k=1)
    out.update(accuracy_m=float(d_pr.mean()), completeness_m=float(d_rp.mean()),
               accuracy_median_m=float(np.median(d_pr)),
               completeness_median_m=float(np.median(d_rp)))
    out['chamfer_m'] = 0.5 * (out['accuracy_m'] + out['completeness_m'])
    for t in thresholds:
        p, r = float(np.mean(d_pr < t)), float(np.mean(d_rp < t))
        cm = round(t * 100)
        out[f'precision_{cm}cm'], out[f'recall_{cm}cm'] = p, r
        out[f'fscore_{cm}cm'] = 2 * p * r / (p + r) if p + r > 0 else 0.0
    return out


def depth_errors(pred: np.ndarray, gt: np.ndarray) -> dict:
    """AbsRel and RMSE of paired depths (meters; only pixels both maps call valid)."""
    pred, gt = np.asarray(pred, np.float64), np.asarray(gt, np.float64)
    if len(gt) == 0:
        return {'abs_rel': None, 'rmse_m': None, 'num_pixels': 0}
    return {'abs_rel': float(np.mean(np.abs(pred - gt) / gt)),
            'rmse_m': float(np.sqrt(np.mean((pred - gt) ** 2))), 'num_pixels': int(len(gt))}
