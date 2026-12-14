"""Per-Gaussian visibility over a set of views: in how many views each Gaussian is seen,
and its largest 2D radius on screen. Used by pruning (prune.min_views) and eval-map.

Each Gaussian's contribution to a view is its summed blending weight over the image,
sum_j alpha_ij T_ij, obtained exactly the way core/uncertainty.py gets it: render a
zero-valued per-Gaussian, per-camera "colour" and take the gradient of the image sum
(the image is linear in the colours, with exactly those weights). A Gaussian counts as
seen in a view when that sum is >= min_weight (in pixels: 0.1 = a tenth of one fully
covered pixel). Occlusion is included: a Gaussian hidden behind a wall gets ~0, unlike a
frustum test.

This is computed from the current map, on demand, rather than accumulated during
training: a Gaussian that was moved, split or relocated by densification is counted
by where it is now, not by its history.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import torch

from gs_explore.core.gaussians import activated


@dataclass
class ViewStats:
    views: torch.Tensor                    # (N,) int32: views with weight >= min_weight
    weight: torch.Tensor                   # (N,) float: blending weight summed over views
    max_radius_px: Optional[torch.Tensor]  # (N,) float, or None if the rasterizer gives no radii


def view_stats(render_fn, params, viewmats: torch.Tensor, Ks: torch.Tensor, width: int,
               height: int, min_weight: float = 0.1, batch: int = 4) -> ViewStats:
    """viewmats (V, 4, 4) world->camera and Ks (V, 3, 3), all views width x height."""
    a = {k: v.detach() for k, v in activated(params).items()}
    n = a['means'].shape[0]
    dev = a['means'].device
    count = torch.zeros(n, dtype=torch.int32, device=dev)
    wsum = torch.zeros(n, dtype=torch.float32, device=dev)
    max_r = torch.zeros(n, dtype=torch.float32, device=dev)
    have_radii = False
    if n == 0:
        return ViewStats(count, wsum, None)
    for s in range(0, len(viewmats), batch):
        vm, K = viewmats[s:s + batch].detach(), Ks[s:s + batch]
        probe = torch.zeros((len(vm), n, 1), device=dev, requires_grad=True)
        out, _, info = render_fn(means=a['means'], quats=a['quats'], scales=a['scales'],
                                 opacities=a['opacities'], colors=probe, viewmats=vm, Ks=K,
                                 width=width, height=height, sh_degree=None,
                                 render_mode='RGB', packed=False)
        (g,) = torch.autograd.grad(out[..., 0].sum(), probe)
        w = g[..., 0]                                                    # (C, N)
        count += (w >= min_weight).sum(0).to(torch.int32)
        wsum += w.sum(0)
        radii = info.get('radii') if isinstance(info, dict) else None
        if radii is not None:
            r = radii.float()
            if r.dim() == 3:                       # gsplat >= 1.5: (C, N, 2) per image axis
                r = r.max(-1).values
            max_r = torch.maximum(max_r, r.max(0).values)
            have_radii = True
    return ViewStats(count, wsum, max_r if have_radii else None)


def sorted_scales(log_scales: torch.Tensor) -> torch.Tensor:
    """(N, 3) scales in meters, ascending per Gaussian: [min, mid, max]."""
    return torch.sort(torch.exp(log_scales), dim=-1).values


def anisotropy(log_scales: torch.Tensor, surfel: bool = False) -> torch.Tensor:
    """(N,) longest / middle axis (3DGS: a needle is long against both others; a flat disc
    is not). surfel=True (2DGS): longer / shorter of the two rendered axes."""
    if surfel:
        s = torch.exp(log_scales[:, :2])
        return s.max(-1).values / s.min(-1).values.clamp_min(1e-12)
    s = sorted_scales(log_scales)
    return s[:, 2] / s[:, 1].clamp_min(1e-12)
