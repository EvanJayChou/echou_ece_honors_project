"""GauSS-MI-style per-Gaussian reliability and view information (design §1, §4.4).

Reimplemented from the paper (Xie et al., RSS 2025, arXiv 2504.21067) using only
gsplat's rasterizer; no code from the GPL-3.0 reference implementation is used. Where
the paper leaves a value unspecified, the default matches the authors' released config.

Model (paper Eqs 4-10, Algorithm 1). Each Gaussian i has log-odds l_i of being
"reliable" (prior 0, i.e. P = 0.5). Observing a keyframe adds, per pixel j it covers,

    l_i += lambda_T * w_ij * L'_j,   L'_j = -log(max(lambda_L * L_j, min_loss))

where w_ij = alpha_i T_i is its blending weight at pixel j and L_j is the per-pixel
loss image  L = c * mean_rgb|C - C_obs| + (1 - c) * |D - D_obs|  (Eq 9, L1 as in the
authors' code, c = 0.95). Low loss raises reliability.

Directional reliability (paper Sec. V-C; detail from the authors' code). Reliability is
kept in four world-frame channels (+x, +y, -x, -y). A view's update to channel k is
weighted by how much the camera-to-Gaussian direction points along it:
|d_x| for +x/-x and |d_y| for +y/-y, on the matching sign.

Information of a candidate view (Eqs 19-20, Algorithm 2). With the expected loss of
an unseen view taken as 0, each Gaussian's information gain is f_i = -log P_i, and

    I(view) = sum_j sum_i w_ij f_i,   f_i = sum_k coeff_ik(view) * (-log P_ik).

Implementation with gsplat:
  * I(view): render f_i as a 1-channel "color" (sh_degree=None); each pixel value is
    sum_i w_ij f_i exactly. We return the per-pixel mean (resolution-independent).
  * Update: render a zero-valued, differentiable per-Gaussian channel x_i and take
    the gradient of sum_j L'_j * out_j. Since out_j = sum_i w_ij x_i, the gradient
    wrt x_i is exactly sum_j w_ij L'_j. A second channel of ones gives sum_j w_ij,
    the "touched" mass.

Deviations from the reference code (recorded in docs/3dgs_design.md):
  * No T > 0.8 gate: every Gaussian is weighted by alpha*T (the paper's Eq 10).
    "Touched" is the summed blending weight, not a hit count.
  * No luminance sensor model P(z|M) (Eq 18): the paper does not specify it and the
    released code does not implement it; pixels are weighted equally.
  * Candidate score is info_weight * I - distance_weight * path_length (paper Eq 23
    with path length as the motion cost); the code's previous-viewpoint penalty is
    replaced by planner.min_goal_separation_m.
"""

from __future__ import annotations

from typing import Dict, Tuple

import torch

from gs_explore.core.config import UncertaintyCfg
from gs_explore.core.gaussians import activated

P_MIN, P_MAX = 1e-4, 1.0 - 1e-4


def directional_coeffs(means: torch.Tensor, centers: torch.Tensor) -> torch.Tensor:
    """(N, 3) means, (C, 3) camera centers -> (C, N, 4) weights for +x, +y, -x, -y."""
    d = means[None] - centers[:, None]
    d = d / d.norm(dim=-1, keepdim=True).clamp_min(1e-9)
    ax, ay = d[..., 0].abs(), d[..., 1].abs()
    zero = torch.zeros_like(ax)
    return torch.stack([torch.where(d[..., 0] >= 0, ax, zero),
                        torch.where(d[..., 1] >= 0, ay, zero),
                        torch.where(d[..., 0] < 0, ax, zero),
                        torch.where(d[..., 1] < 0, ay, zero)], dim=-1)


def reliability(params) -> torch.Tensor:
    """(N, 4) probabilities P(reliable) per direction channel."""
    return torch.sigmoid(params['reli']).clamp(P_MIN, P_MAX)


class GaussMI:
    def __init__(self, cfg: UncertaintyCfg, render_fn, sh_degree: int, packed: bool = False):
        self.cfg = cfg
        self.render_fn = render_fn
        self.sh_degree = sh_degree
        self.packed = packed
        self.done_smoothed = 0.0
        self.updates = 0

    def _render(self, a: Dict[str, torch.Tensor], colors, viewmats, Ks, w, h, sh_degree, mode):
        return self.render_fn(means=a['means'], quats=a['quats'], scales=a['scales'],
                              opacities=a['opacities'], colors=colors, viewmats=viewmats,
                              Ks=Ks, width=w, height=h, sh_degree=sh_degree,
                              render_mode=mode, packed=self.packed)

    def loss_image(self, rgb: torch.Tensor, depth: torch.Tensor, gt_rgb: torch.Tensor,
                   gt_depth: torch.Tensor) -> torch.Tensor:
        """Per-pixel L (Eq 9). Pixels without color or depth evidence contribute 0."""
        c = self.cfg.loss_rgb_weight
        rgb_mask = (gt_rgb.sum(-1) > 0.01)[..., None]
        d_mask = gt_depth > 0.01
        l_rgb = (rgb * rgb_mask - gt_rgb * rgb_mask).abs().mean(-1)
        l_d = (depth * d_mask - gt_depth * d_mask).abs()
        return c * l_rgb + (1 - c) * l_d

    def update(self, params, view) -> Dict[str, float]:
        """Fold one observed keyframe (a TrainView) into the reliability log-odds."""
        cfg = self.cfg
        a = {k: v.detach() for k, v in activated(params).items()}
        vm, K = view.viewmat[None], view.K[None]
        with torch.no_grad():
            out, _, _ = self._render(a, a['colors'], vm, K, view.width, view.height,
                                     self.sh_degree, 'RGB+ED')
            L = self.loss_image(out[0, ..., :3], out[0, ..., 3],
                                view.rgb.float() / 255.0, view.depth)
            Lp = -torch.log((cfg.lambda_L * L).clamp_min(cfg.min_loss))
        probe = torch.zeros((a['means'].shape[0], 2), device=a['means'].device, requires_grad=True)
        out2, _, _ = self._render(a, probe, vm, K, view.width, view.height, None, 'RGB')
        objective = (out2[0, ..., 0] * Lp).sum() + out2[0, ..., 1].sum()
        (grad,) = torch.autograd.grad(objective, probe)
        weighted_loss, mass = grad[:, 0], grad[:, 1]
        coeff = directional_coeffs(a['means'], view.T_world_cam[None, :3, 3])[0]
        clip = cfg.logodds_clip
        z = (cfg.lambda_T * weighted_loss[:, None] * coeff).clamp(-clip, clip)
        touched = mass >= cfg.touch_min_weight
        z[~touched] = 0.0
        with torch.no_grad():
            params['reli'].data = (params['reli'].data + z).clamp(-clip, clip)
        self.updates += 1
        return {'mean_loss': float(L.mean()), 'touched': int(touched.sum())}

    @torch.no_grad()
    def information(self, params, T_world_cams: torch.Tensor, K: torch.Tensor,
                    width: int, height: int) -> torch.Tensor:
        """(C,) mean per-pixel information of candidate camera poses (C, 4, 4)."""
        return self.information_image(params, T_world_cams, K, width, height).mean(dim=(1, 2))

    @torch.no_grad()
    def information_image(self, params, T_world_cams: torch.Tensor, K: torch.Tensor,
                          width: int, height: int) -> torch.Tensor:
        """(C, H, W) per-pixel information sum_i w_ij f_i (what `information` averages)."""
        a = {k: v.detach() for k, v in activated(params).items()}
        f = -torch.log(reliability(params))                               # (N, 4)
        coeff = directional_coeffs(a['means'], T_world_cams[:, :3, 3])    # (C, N, 4)
        fc = (coeff * f[None]).sum(-1, keepdim=True)                      # (C, N, 1)
        viewmats = torch.linalg.inv(T_world_cams)
        Ks = K[None].expand(len(T_world_cams), 3, 3)
        out, _, _ = self._render(a, fc, viewmats, Ks, width, height, None, 'RGB')
        return out[..., 0]

    def done(self, params) -> Tuple[float, float, bool]:
        """(raw fraction, smoothed fraction, done?) of Gaussians with mean P > tau."""
        cfg = self.cfg
        n = params['reli'].shape[0]
        raw = float((reliability(params).mean(-1) > cfg.done_prob).float().mean()) if n else 0.0
        s = cfg.done_smoothing
        self.done_smoothed = s * self.done_smoothed + (1 - s) * raw
        return raw, self.done_smoothed, self.updates >= 2 and self.done_smoothed > cfg.done_fraction
