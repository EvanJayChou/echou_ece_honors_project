"""The ONE training loop (design §3): `Trainer.step(n)` serves online cycles and
offline retrains; only the config differs.

Conventions follow gsplat's examples/simple_trainer.py (v1.5): one Adam per parameter,
means learning rate scaled by the scene size, strategy pre/post-backward hooks, SH
degree raised every `sh_degree_interval` steps.

Offline-only options (config.py rejects them online), all off by default:
  model.type 2dgs           gsplat.rasterization_2dgs with the normal-consistency and
                            distortion losses and DefaultStrategy(key_for_gradient=
                            'gradient_2dgs'), as examples/simple_trainer_2dgs.py
  model.rasterize_mode      'antialiased' is passed to gsplat.rasterization
  train.pose_opt            per-keyframe SE(3) correction, as simple_trainer's
                            CameraOptModule (9-D: translation + 6D rotation, zero init,
                            right-multiplied onto camera-to-world; Adam with weight decay,
                            lr decayed to 0.01x)
  train.appearance affine   per-keyframe 3x3 + bias colour transform on the render (loss
                            only), optimized like a 1x1x1 bilateral grid from
                            examples/lib_bilagrid.py, with an L2 pull to identity

Map-quality options (config sections flatten / depth_sup / prune), all off by default:
  flatten     min-scale loss (Gaussians -> surface discs) + anisotropy penalty (no needles)
  depth_sup   L1 of rendered depth vs the GLIM map projected into each keyframe (offline)
  prune       every prune.every steps remove Gaussians that are faint, seen in too few
              training views (core/visibility.py), too large, needle-shaped, or (optional)
              far from the GLIM map; plus opacity resets for mcmc / none. Each step's
              per-criterion counts are in Trainer.prune_log (offline)
Every loss term's mean is reported per step() in StepStats.loss_terms.
"""

from __future__ import annotations

import dataclasses
import math
import logging
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence

import numpy as np
import torch

from gs_explore.core.config import Config, ConfigError
from gs_explore.core.gaussians import (_empty, activated, append_gaussians,
                                       backproject_rgbd, make_gaussians, remove_gaussians,
                                       surfel_quats, to_parameters)
from gs_explore.core.geometry import drop_depth_edges, invert_pose
from gs_explore.core.metrics import ssim
from gs_explore.core.render import ModelSpec, RenderFn, model_render_fn
from gs_explore.core.runpkg import Intrinsics, resize_image
from gs_explore.core.visibility import anisotropy, sorted_scales, view_stats

log = logging.getLogger(__name__)


class TrainingTimeout(RuntimeError):
    """Offline wall-clock limit hit: the run is invalid, never silently shortened."""


@dataclass
class TrainView:
    """One posed RGB-D keyframe at training resolution, resident on the device."""
    rgb: torch.Tensor           # uint8 (H, W, 3), RGB
    depth: torch.Tensor         # float32 (H, W) meters, 0 = invalid
    K: torch.Tensor             # (3, 3)
    T_world_cam: torch.Tensor   # (4, 4)
    viewmat: torch.Tensor       # (4, 4) world -> camera
    stamp_ns: int
    rgb_np: np.ndarray          # host copies for depth back-projection
    depth_np: np.ndarray
    K_np: np.ndarray
    T_np: np.ndarray
    lidar_depth: Optional[torch.Tensor] = None   # (H, W) meters, 0 = none (depth_sup only)

    @property
    def height(self) -> int:
        return self.rgb.shape[0]

    @property
    def width(self) -> int:
        return self.rgb.shape[1]


def make_view(rgb: np.ndarray, depth_m: np.ndarray, intr: Intrinsics, T_world_cam: np.ndarray,
              downscale: int, device, stamp_ns: int = 0) -> TrainView:
    rgb_s = resize_image(rgb, downscale)
    depth_s = resize_image(depth_m, downscale, depth=True)
    K = intr.scaled(downscale).K()
    T = np.asarray(T_world_cam, dtype=np.float64)
    f = lambda a: torch.as_tensor(np.ascontiguousarray(a), dtype=torch.float32, device=device)  # noqa: E731
    return TrainView(
        rgb=torch.as_tensor(np.ascontiguousarray(rgb_s), device=device),
        depth=f(depth_s), K=f(K), T_world_cam=f(T), viewmat=f(invert_pose(T)),
        stamp_ns=int(stamp_ns), rgb_np=rgb_s, depth_np=depth_s.astype(np.float32),
        K_np=K, T_np=T,
    )


def views_from_package(pkg, indices: Sequence[int], cfg: Config, device,
                       T_fix: Optional[np.ndarray] = None) -> List[TrainView]:
    """Load frames of a RunPackage as TrainViews (optionally re-framed: T_fix @ T_world_cam).
    With depth_sup.enabled each view also gets the package's map.ply projected into it."""
    from gs_explore.core.lidar import lidar_depth_for, transform_cloud

    pts = transform_cloud(pkg.map_points(), T_fix) if cfg.depth_sup.enabled else None
    out = []
    for i in indices:
        T = pkg.frames[i].T_world_cam if T_fix is None else T_fix @ pkg.frames[i].T_world_cam
        v = make_view(pkg.load_rgb(i), pkg.load_depth_m(i), pkg.intrinsics, T,
                      cfg.camera.image_downscale, device, pkg.frames[i].stamp_ns)
        if pts is not None:
            d = lidar_depth_for(pts, v.K_np, v.T_np, v.width, v.height, cfg.depth_sup)
            v.lidar_depth = torch.as_tensor(d, dtype=torch.float32, device=device)
        out.append(v)
    return out


@dataclass
class StepStats:
    iters: int = 0
    seconds: float = 0.0
    loss_mean: float = float('nan')
    hit_time_limit: bool = False
    num_gaussians: int = 0
    loss_terms: Dict[str, float] = field(default_factory=dict)   # per-term means


def _make_strategy(cfg: Config):
    s = cfg.strategy
    if s.type == 'none':
        return None
    from gsplat.strategy import DefaultStrategy, MCMCStrategy

    cls = MCMCStrategy if s.type == 'mcmc' else DefaultStrategy
    valid = {f.name for f in dataclasses.fields(cls)}
    unknown = sorted(set(s.params) - valid)
    if unknown:
        raise ConfigError(f'strategy.params: unknown {unknown} for {cls.__name__}; valid: {sorted(valid)}')
    if s.type == 'mcmc' and s.params.get('cap_max', 1_000_000) > cfg.model.max_gaussians:
        raise ConfigError('strategy.params.cap_max must be <= model.max_gaussians')
    params = dict(s.params)
    if cfg.model.type == '2dgs':                 # densify on the 2DGS gradient (gsplat example)
        params['key_for_gradient'] = 'gradient_2dgs'
    return cls(**params)


def rotation_6d_to_matrix(d6: torch.Tensor) -> torch.Tensor:
    """Zhou et al. 6D rotation -> matrix (Gram-Schmidt), as gsplat examples/utils.py."""
    a1, a2 = d6[..., :3], d6[..., 3:]
    b1 = torch.nn.functional.normalize(a1, dim=-1)
    b2 = a2 - (b1 * a2).sum(-1, keepdim=True) * b1
    b2 = torch.nn.functional.normalize(b2, dim=-1)
    b3 = torch.cross(b1, b2, dim=-1)
    return torch.stack((b1, b2, b3), dim=-2)


_IDENTITY_6D = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0)


def pose_correction(deltas: torch.Tensor) -> torch.Tensor:
    """(..., 9) [dx(3), drot(6)] -> (..., 4, 4), applied as T_world_cam @ correction
    (gsplat examples/utils.py CameraOptModule.forward)."""
    ident = torch.tensor(_IDENTITY_6D, dtype=deltas.dtype, device=deltas.device)
    rot = rotation_6d_to_matrix(deltas[..., 3:] + ident)
    T = torch.eye(4, dtype=deltas.dtype, device=deltas.device).repeat(*deltas.shape[:-1], 1, 1)
    T[..., :3, :3] = rot
    T[..., :3, 3] = deltas[..., :3]
    return T


def rigid_inverse(T: torch.Tensor) -> torch.Tensor:
    R, t = T[..., :3, :3], T[..., :3, 3:]
    Rt = R.transpose(-1, -2)
    out = torch.eye(4, dtype=T.dtype, device=T.device).repeat(*T.shape[:-2], 1, 1)
    out[..., :3, :3] = Rt
    out[..., :3, 3:] = -Rt @ t
    return out


def apply_affine_color(rgb: torch.Tensor, delta: torch.Tensor) -> torch.Tensor:
    """rgb (..., 3) through the colour transform (I + delta[:, :3]) rgb + delta[:, 3]."""
    A = torch.eye(3, dtype=rgb.dtype, device=rgb.device) + delta[:, :3]
    return rgb @ A.T + delta[:, 3]


def prune_summary(prune_log: List[dict]) -> dict:
    """Totals of Trainer.prune_log: Gaussians removed per criterion, steps, resets."""
    prunes = [e for e in prune_log if e.get('event') == 'prune']
    by: Dict[str, int] = {}
    for e in prunes:
        for k, n in e['removed_by'].items():
            by[k] = by.get(k, 0) + n
    return {'prune_steps': len(prunes), 'removed_total': sum(e['removed'] for e in prunes),
            'removed_by': by, 'opacity_resets': sum(e.get('event') == 'opacity_reset'
                                                    for e in prune_log),
            'seconds': round(sum(e.get('seconds', 0.0) for e in prunes), 1)}


def attach_lidar_map(trainer: 'Trainer', pkg) -> None:
    """prune.lidar_floaters: give the trainer the run package's GLIM map (its world frame)."""
    p = trainer.cfg.prune
    if p.enabled and p.lidar_floaters:
        trainer.set_lidar_map(pkg.map_points())


class Trainer:
    def __init__(self, cfg: Config, device, render_fn: Optional[RenderFn] = None,
                 total_iters: Optional[int] = None, generator: Optional[torch.Generator] = None):
        self.cfg = cfg
        self.device = torch.device(device)
        self.spec = ModelSpec.from_cfg(cfg)
        # render_fn: the model type's rasterizer (rasterization / rasterization_2dgs), or None
        self.render_fn = model_render_fn(self.spec, render_fn)
        self.total_iters = total_iters          # lr decay horizon; None = constant lr
        self.gen = generator if generator is not None else torch.Generator().manual_seed(cfg.seed)
        self.params = to_parameters(_empty(cfg.model.sh_degree, self.device), self.device)
        self.optimizers: Dict[str, torch.optim.Optimizer] = {}
        self.strategy = _make_strategy(cfg)
        self.strategy_state: Optional[dict] = None
        self.views: List[TrainView] = []
        self.step_count = 0
        self.scene_scale: Optional[float] = (None if cfg.train.scene_scale == 'auto'
                                             else float(cfg.train.scene_scale))
        self._perm: List[int] = []
        self.seed_stats = {'seeded': 0, 'masked_out': 0, 'pruned': 0, 'dropped_at_cap': 0}
        self.capped = 0                      # removed by _enforce_cap (2DGS)
        # per-training-view corrections (train.pose_opt, train.appearance), row i = views[i]
        self.pose_deltas: Optional[torch.nn.Parameter] = None      # (V, 9)
        self.color_deltas: Optional[torch.nn.Parameter] = None     # (V, 3, 4)
        self.view_optimizers: Dict[str, torch.optim.Optimizer] = {}
        self._terms: Dict[str, torch.Tensor] = {}    # loss terms of the last _loss()
        self.prune_log: List[dict] = []              # one entry per prune / reset step
        self._lidar_tree = None                      # prune.lidar_floaters (set_lidar_map)

    # ── data ──
    @property
    def num_gaussians(self) -> int:
        return int(self.params['means'].shape[0])

    def add_views(self, views: Sequence[TrainView]) -> int:
        """Register keyframes and seed Gaussians from their depth. Returns # added.

        Views are seeded one at a time, so with model.init.seed_mask_alpha each one only
        fills in what the map (including the views before it) doesn't explain yet. At
        max_gaussians, model.prune_opacity makes room by removing the faintest Gaussians;
        seeds that still don't fit are dropped (counted in seed_stats['dropped_at_cap'])."""
        if not views:
            return 0
        c = self.cfg.camera
        if c.depth_edge_rel is not None:
            for v in views:
                v.depth_np = drop_depth_edges(v.depth_np, c.depth_edge_rel)
                v.depth = torch.as_tensor(v.depth_np, dtype=torch.float32, device=self.device)
        self.views.extend(views)
        t = self.cfg.train
        if t.pose_opt:
            self._extend_view_param('pose', 9, t.pose_opt_lr, t.pose_opt_reg)
        if t.appearance == 'affine':
            self._extend_view_param('color', (3, 4), t.appearance_lr, 0.0)
        if self.scene_scale is None:
            centers = np.stack([v.T_np[:3, 3] for v in self.views])
            spread = np.linalg.norm(centers - centers.mean(0), axis=1).max()
            self.scene_scale = max(1.1 * float(spread), 1.0)
        m = self.cfg.model
        added = 0
        for v in views:
            mask = self._seed_mask(v)
            pts, cols, rads, pix = backproject_rgbd(v.rgb_np, v.depth_np, v.K_np, v.T_np,
                                                    m.init.pixel_stride, c.depth_min_m,
                                                    c.depth_max_m, mask, return_pixels=True)
            quats = (surfel_quats(v.depth_np, v.K_np, v.T_np, *pix)
                     if self.spec.type == '2dgs' else None)
            if mask is not None:          # sample grid of backproject_depth
                st = m.init.pixel_stride
                self.seed_stats['masked_out'] += int((~mask[st // 2::st, st // 2::st]).sum())
            room = m.max_gaussians - self.num_gaussians
            if len(pts) > room and m.prune_opacity is not None and self.optimizers:
                room += self._prune_faint(len(pts) - room, m.prune_opacity)
            if len(pts) > room:
                self.seed_stats['dropped_at_cap'] += len(pts) - max(room, 0)
                keep = torch.randperm(len(pts), generator=self.gen)[:max(room, 0)].sort().values.numpy()
                pts, cols, rads = pts[keep], cols[keep], rads[keep]
                quats = None if quats is None else quats[keep]
            new = make_gaussians(pts, cols, rads, m.sh_degree, m.init.opacity, self.device,
                                 quats=quats)
            if not self.optimizers:
                self.params = to_parameters(new, self.device)
                self._init_optimizers()
            else:
                append_gaussians(self.params, self.optimizers, new, self.strategy_state)
            added += len(pts)
        self.seed_stats['seeded'] += added
        return added

    @torch.no_grad()
    def _seed_mask(self, v: TrainView) -> Optional[np.ndarray]:
        """Pixels the current map doesn't explain: low rendered opacity, or (optionally) a
        rendered surface well behind the observed one. None = seed everywhere."""
        init = self.cfg.model.init
        if init.seed_mask_alpha is None or self.num_gaussians == 0:
            return None
        out, alpha, _ = self.render(v.viewmat[None], v.K[None], v.width, v.height,
                                    render_mode='RGB+ED')
        alpha = alpha[0, ..., 0]
        mask = alpha < init.seed_mask_alpha
        if init.seed_mask_depth_rel is not None:
            obs = v.depth
            mask |= (obs > 0) & (out[0, ..., 3] - obs > init.seed_mask_depth_rel * obs)
        return mask.cpu().numpy()

    @torch.no_grad()
    def _prune_faint(self, need: int, max_opacity: float) -> int:
        """Remove up to `need` Gaussians with opacity < max_opacity, faintest first."""
        op = torch.sigmoid(self.params['opacities'])
        cand = torch.nonzero(op < max_opacity).squeeze(1)
        if len(cand) == 0:
            return 0
        drop = cand[torch.argsort(op[cand])[:need]]
        keep = torch.ones(self.num_gaussians, dtype=torch.bool, device=op.device)
        keep[drop] = False
        remove_gaussians(self.params, self.optimizers, keep, self.strategy_state)
        self.seed_stats['pruned'] += len(drop)
        return len(drop)

    @torch.no_grad()
    def _limit_shapes(self) -> None:
        m = self.cfg.model
        s = self.params['scales']
        if s.shape[0] == 0 or (m.max_scale_m is None and m.max_anisotropy is None):
            return
        if m.max_anisotropy is not None and self.spec.type == '2dgs':
            # surfels: only the two in-plane axes are rendered; longest <= k x shorter
            s2 = s.data[:, :2]
            lo = s2.min(dim=1).values
            s.data[:, :2] = torch.minimum(s2, (lo + math.log(m.max_anisotropy))[:, None])
        elif m.max_anisotropy is not None:
            mid = s.data.median(dim=1).values
            s.data.copy_(torch.minimum(s.data, (mid + math.log(m.max_anisotropy))[:, None]))
        if m.max_scale_m is not None:
            s.data.clamp_(max=math.log(m.max_scale_m))

    def _init_optimizers(self) -> None:
        lr = self.cfg.train.lr
        rates = {'means': lr.means * self.scene_scale, 'scales': lr.scales, 'quats': lr.quats,
                 'opacities': lr.opacities, 'sh0': lr.sh0, 'shN': lr.shN}
        self.optimizers = {
            name: torch.optim.Adam([{'params': self.params[name], 'lr': rate, 'name': name}],
                                   eps=1e-15)
            for name, rate in rates.items()
        }
        if self.strategy is not None:
            self.strategy.check_sanity(self.params, self.optimizers)
            if self.cfg.strategy.type == 'default':
                self.strategy_state = self.strategy.initialize_state(scene_scale=self.scene_scale)
            else:
                self.strategy_state = self.strategy.initialize_state()

    # ── per-view corrections (offline: train.pose_opt, train.appearance) ──
    def _extend_view_param(self, name: str, shape, lr: float, weight_decay: float) -> None:
        """Grow `<name>_deltas` to one row per view; new rows are zero (= identity) and the
        Adam moments of existing rows are kept, as append_gaussians does."""
        attr = f'{name}_deltas'
        old = getattr(self, attr)
        n_old = 0 if old is None else old.shape[0]
        n_new = len(self.views) - n_old
        if n_new <= 0:
            return
        shape = tuple(shape) if isinstance(shape, (tuple, list)) else (shape,)
        zeros = torch.zeros((n_new, *shape), device=self.device)
        p = torch.nn.Parameter(zeros if old is None else torch.cat([old.data, zeros]))
        opt = self.view_optimizers.get(name)
        if opt is None:
            # pose: simple_trainer's Adam (default eps, weight decay = pose_opt_reg);
            # color: the bilateral grid's Adam (eps 1e-15)
            eps = 1e-8 if name == 'pose' else 1e-15
            self.view_optimizers[name] = torch.optim.Adam([p], lr=lr, eps=eps,
                                                          weight_decay=weight_decay)
        else:
            state = opt.state.pop(old, {})
            for key, v in list(state.items()):
                if key != 'step' and torch.is_tensor(v) and v.dim() > 0 and v.shape[0] == n_old:
                    state[key] = torch.cat([v, torch.zeros((n_new, *v.shape[1:]),
                                                           device=v.device, dtype=v.dtype)])
            opt.param_groups[0]['params'] = [p]
            if state:
                opt.state[p] = state
        setattr(self, attr, p)

    def _set_view_lrs(self) -> None:
        """gsplat's schedules: pose lr decays to 0.01x over the run (ExponentialLR); the
        colour transform warms up linearly from 0.01x over 1000 steps, then decays the same
        way (the bilateral grid's LinearLR + ExponentialLR)."""
        if not self.view_optimizers:
            return
        t, s = self.cfg.train, self.step_count
        decay = 0.01 ** min(s / self.total_iters, 1.0) if self.total_iters else 1.0
        if 'pose' in self.view_optimizers:
            self.view_optimizers['pose'].param_groups[0]['lr'] = t.pose_opt_lr * decay
        if 'color' in self.view_optimizers:
            warm = 0.01 + 0.99 * min(s, 1000) / 1000
            self.view_optimizers['color'].param_groups[0]['lr'] = t.appearance_lr * warm * decay

    def _train_viewmat(self, i: int, v: TrainView) -> torch.Tensor:
        if self.pose_deltas is None:
            return v.viewmat
        return rigid_inverse(v.T_world_cam @ pose_correction(self.pose_deltas[i]))

    @torch.no_grad()
    def train_poses(self) -> List[np.ndarray]:
        """T_world_cam of every training view, including its learned correction."""
        if self.pose_deltas is None:
            return [v.T_np for v in self.views]
        C = pose_correction(self.pose_deltas.detach().double()).cpu().numpy()
        return [v.T_np @ C[i] for i, v in enumerate(self.views)]

    @torch.no_grad()
    def correction_stats(self) -> dict:
        """Size of the learned per-view corrections (empty if neither option is on)."""
        out = {}
        if self.pose_deltas is not None:
            C = pose_correction(self.pose_deltas.detach().double())
            dt = C[:, :3, 3].norm(dim=-1) * 1000
            cos = ((C[:, 0, 0] + C[:, 1, 1] + C[:, 2, 2] - 1) / 2).clamp(-1, 1)
            dr = torch.rad2deg(torch.arccos(cos))
            out['pose_correction'] = {'trans_mm_mean': float(dt.mean()), 'trans_mm_max': float(dt.max()),
                                      'rot_deg_mean': float(dr.mean()), 'rot_deg_max': float(dr.max())}
        if self.color_deltas is not None:
            d = self.color_deltas.detach()
            gains = (torch.eye(3, device=d.device) + d[:, :, :3]).diagonal(dim1=-2, dim2=-1)
            out['color_correction'] = {
                'gain_min': float(gains.min()), 'gain_max': float(gains.max()),
                'bias_abs_max': float(d[:, :, 3].abs().max()),
                'offdiag_abs_max': float((d[:, :, :3] - torch.diag_embed(
                    d[:, :, :3].diagonal(dim1=-2, dim2=-1))).abs().max())}
        return out

    @torch.no_grad()
    def _enforce_cap(self) -> None:
        """DefaultStrategy (2DGS) has no cap: drop the faintest Gaussians beyond
        model.max_gaussians after each densification, so memory stays bounded."""
        excess = self.num_gaussians - self.cfg.model.max_gaussians
        if excess <= 0:
            return
        op = torch.sigmoid(self.params['opacities'])
        keep = torch.ones(self.num_gaussians, dtype=torch.bool, device=op.device)
        keep[torch.argsort(op)[:excess]] = False
        remove_gaussians(self.params, self.optimizers, keep, self.strategy_state)
        self.capped += excess

    # ── training ──
    def _means_lr(self) -> float:
        lr = self.cfg.train.lr
        base = lr.means * self.scene_scale
        if not self.total_iters:
            return base
        return base * lr.means_final_factor ** min(self.step_count / self.total_iters, 1.0)

    def _sample_index(self) -> int:
        n = len(self.views)
        w = self.cfg.train.window
        if w is None:
            if not self._perm:
                self._perm = torch.randperm(n, generator=self.gen).tolist()
            return self._perm.pop()
        if torch.rand(1, generator=self.gen).item() < w.random_fraction or n <= w.recent_keyframes:
            return int(torch.randint(n, (1,), generator=self.gen).item())
        return n - 1 - int(torch.randint(w.recent_keyframes, (1,), generator=self.gen).item())

    def render(self, viewmats: torch.Tensor, Ks: torch.Tensor, width: int, height: int,
               sh_degree: Optional[int] = None, render_mode: str = 'RGB', params=None,
               colors: Optional[torch.Tensor] = None, **kw):
        """Render the current model. `colors` overrides SH colors (then sh_degree=None)."""
        a = activated(params if params is not None else self.params)
        use_sh = colors is None
        if use_sh and sh_degree is None:
            sh_degree = self.cfg.model.sh_degree
        return self.render_fn(
            means=a['means'], quats=a['quats'], scales=a['scales'], opacities=a['opacities'],
            colors=a['colors'] if use_sh else colors, viewmats=viewmats, Ks=Ks,
            width=width, height=height, sh_degree=sh_degree if use_sh else None,
            render_mode=render_mode, packed=self.cfg.train.packed, **kw)

    def _loss(self, i: int, v: TrainView):
        t, mcfg = self.cfg.train, self.cfg.model
        sh_deg = min(self.step_count // t.sh_degree_interval, mcfg.sh_degree)
        need_depth = t.loss.lambda_depth > 0
        lidar_sup = self.cfg.depth_sup.enabled and v.lidar_depth is not None
        absgrad = bool(getattr(self.strategy, 'absgrad', False))
        kw = {}
        if self.spec.type == '2dgs':
            # simple_trainer_2dgs.py: depth is always rendered (normals from depth)
            mode = 'RGB+ED' if need_depth or lidar_sup else 'RGB+D'
            if t.loss.lambda_dist > 0:
                kw['distloss'] = True
        else:
            mode = 'RGB+ED' if need_depth or lidar_sup else 'RGB'
        renders, alphas, info = self.render(self._train_viewmat(i, v)[None], v.K[None],
                                            v.width, v.height, sh_degree=sh_deg,
                                            render_mode=mode, absgrad=absgrad, **kw)
        rgb = renders[0, ..., :3]
        if self.color_deltas is not None:
            rgb = apply_affine_color(rgb, self.color_deltas[i])
        gt = v.rgb.float() / 255.0
        l1 = (rgb - gt).abs().mean()
        loss = (1 - t.loss.lambda_dssim) * l1 + t.loss.lambda_dssim * (1 - ssim(rgb, gt))
        terms = {'photo': loss}
        if need_depth:
            valid = v.depth > 0
            if valid.any():
                terms['depth'] = t.loss.lambda_depth * (renders[0, ..., 3] - v.depth)[valid].abs().mean()
                loss = loss + terms['depth']
        if lidar_sup:
            valid = v.lidar_depth > 0
            if valid.any():
                terms['depth_sup'] = self.cfg.depth_sup.weight * (
                    renders[0, ..., 3] - v.lidar_depth)[valid].abs().mean()
                loss = loss + terms['depth_sup']
        if self.spec.type == '2dgs':
            terms['2dgs_reg'] = self._2dgs_regularizers(alphas, info)
            loss = loss + terms['2dgs_reg']
        if self.color_deltas is not None and t.appearance_reg > 0:
            terms['appearance_reg'] = t.appearance_reg * self.color_deltas[i].pow(2).mean()
            loss = loss + terms['appearance_reg']
        if self.cfg.strategy.type == 'mcmc':
            s = self.cfg.strategy
            reg_o = s.opacity_reg * torch.sigmoid(self.params['opacities']).mean()
            reg_s = s.scale_reg * torch.exp(self.params['scales']).mean()
            loss = loss + reg_o + reg_s                # same order as before (bit-identical)
            terms['mcmc_reg'] = reg_o.detach() + reg_s.detach()
        if self.cfg.flatten.enabled and self.num_gaussians:
            terms.update(self._flatten_terms())
            loss = loss + terms['flat'] + terms['aniso']
        self._terms = terms
        return loss, info

    def _flatten_terms(self) -> Dict[str, torch.Tensor]:
        """flatten.weight * mean min-axis scale (m), flatten.aniso_weight * mean
        relu(longest / middle axis - aniso_ratio)."""
        f = self.cfg.flatten
        s = sorted_scales(self.params['scales'])
        ratio = s[:, 2] / s[:, 1].clamp_min(1e-12)
        return {'flat': f.weight * s[:, 0].mean(),
                'aniso': f.aniso_weight * torch.relu(ratio - f.aniso_ratio).mean()}

    def _2dgs_regularizers(self, alphas: torch.Tensor, info: dict) -> torch.Tensor:
        """Normal consistency and distortion, as gsplat's simple_trainer_2dgs.py (each off
        until its start step)."""
        lc = self.cfg.train.loss
        out = alphas.new_zeros(())
        if lc.lambda_normal > 0 and self.step_count > lc.normal_start_iter:
            n = info['2dgs_normals'].reshape(-1, 3)
            nd = info['2dgs_normals_from_depth'].reshape(-1, 3) * alphas.detach().reshape(-1, 1)
            out = out + lc.lambda_normal * (1 - (n * nd).sum(-1)).mean()
        if lc.lambda_dist > 0 and self.step_count > lc.dist_start_iter:
            out = out + lc.lambda_dist * info['2dgs_distort'].mean()
        return out

    def step(self, n: int, time_limit_s: Optional[float] = None,
             raise_on_timeout: bool = False) -> StepStats:
        if not self.views:
            raise RuntimeError('no keyframes: add_views() first')
        t0 = time.monotonic()
        stats = StepStats()
        total = 0.0
        term_sums: Dict[str, torch.Tensor] = {}
        for _ in range(n):
            if time_limit_s is not None and time.monotonic() - t0 > time_limit_s:
                if raise_on_timeout:
                    raise TrainingTimeout(f'wall-clock limit {time_limit_s:.0f}s hit after '
                                          f'{stats.iters} of {n} iterations')
                stats.hit_time_limit = True
                break
            i = self._sample_index()
            self._set_view_lrs()
            loss, info = self._loss(i, self.views[i])
            if self.cfg.strategy.type == 'default':
                self.strategy.step_pre_backward(self.params, self.optimizers,
                                                self.strategy_state, self.step_count, info)
            loss.backward()
            for opt in self.optimizers.values():
                opt.step()
                opt.zero_grad(set_to_none=True)
            for opt in self.view_optimizers.values():
                opt.step()
                opt.zero_grad(set_to_none=True)
            means_lr = self._means_lr()
            self.optimizers['means'].param_groups[0]['lr'] = means_lr
            if self.cfg.strategy.type == 'default':
                self.strategy.step_post_backward(self.params, self.optimizers, self.strategy_state,
                                                 self.step_count, info, packed=self.cfg.train.packed)
                if self.spec.type == '2dgs':
                    self._enforce_cap()
            elif self.cfg.strategy.type == 'mcmc':
                self.strategy.step_post_backward(self.params, self.optimizers, self.strategy_state,
                                                 self.step_count, info, lr=means_lr)
            self._limit_shapes()
            self.step_count += 1
            self._prune_and_reset()
            stats.iters += 1
            total += float(loss.item())
            for k, v in self._terms.items():
                term_sums[k] = term_sums.get(k, 0.0) + v.detach()
        stats.seconds = time.monotonic() - t0
        stats.loss_mean = total / stats.iters if stats.iters else float('nan')
        stats.loss_terms = {k: float(v) / stats.iters for k, v in term_sums.items()}
        stats.num_gaussians = self.num_gaussians
        return stats

    # ── pruning (prune.*; offline) ──
    def set_lidar_map(self, points: np.ndarray) -> None:
        """The GLIM map, in the training views' world frame, for prune.lidar_floaters."""
        from scipy.spatial import cKDTree

        self._lidar_tree = cKDTree(np.asarray(points, dtype=np.float64))

    def view_counts(self, min_weight: Optional[float] = None, batch: Optional[int] = None):
        """core/visibility.view_stats over the training views at their (corrected) poses."""
        p = self.cfg.prune
        vm = torch.stack([self._train_viewmat(i, v).detach() for i, v in enumerate(self.views)])
        Ks = torch.stack([v.K for v in self.views])
        v0 = self.views[0]
        return view_stats(self.render_fn, self.params, vm, Ks, v0.width, v0.height,
                          p.visibility_min_weight if min_weight is None else min_weight,
                          p.visibility_batch if batch is None else batch)

    def _prune_and_reset(self) -> None:
        p, s = self.cfg.prune, self.step_count
        if not p.enabled:
            return
        if s >= p.start_iter and (p.stop_iter is None or s <= p.stop_iter) and s % p.every == 0:
            self._prune()
        # resets need a full interval to recover before the end (gsplat stops them at
        # refine_stop_iter for the same reason); DefaultStrategy resets on its own
        r = p.opacity_reset_every
        if (r and self.cfg.strategy.type != 'default' and s % r == 0 and self.total_iters
                and s + r <= self.total_iters and (p.stop_iter is None or s <= p.stop_iter)):
            self._reset_opacity()

    @torch.no_grad()
    def _prune_masks(self) -> Dict[str, torch.Tensor]:
        """Per criterion, in order a-e, a bool (N,) of Gaussians it would remove."""
        p = self.cfg.prune
        crit: Dict[str, torch.Tensor] = {}
        if p.min_opacity is not None:
            crit['opacity'] = torch.sigmoid(self.params['opacities']) < p.min_opacity
        if p.min_views is not None:
            with torch.enable_grad():
                vs = self.view_counts()
            crit['views'] = vs.views < p.min_views
        log_s = self.params['scales']
        if p.max_world_scale is not None:
            crit['scale'] = torch.exp(log_s).max(-1).values > p.max_world_scale * self.scene_scale
        if p.max_aniso is not None:
            crit['aniso'] = anisotropy(log_s, surfel=self.spec.type == '2dgs') > p.max_aniso
        if p.lidar_floaters:
            if self._lidar_tree is None:
                raise RuntimeError('prune.lidar_floaters needs Trainer.set_lidar_map() first')
            d, _ = self._lidar_tree.query(self.params['means'].detach().cpu().numpy(), k=1,
                                          distance_upper_bound=p.lidar_dist)
            crit['lidar'] = torch.as_tensor(~np.isfinite(d), device=log_s.device)
        return crit

    @torch.no_grad()
    def _prune(self) -> None:
        n0 = self.num_gaussians
        if n0 == 0:
            return
        t0 = time.monotonic()
        crit = self._prune_masks()
        remove = torch.zeros(n0, dtype=torch.bool, device=self.params['means'].device)
        removed_by = {}
        for name, m in crit.items():       # attributed to the first criterion that hits
            removed_by[name] = int((m & ~remove).sum())
            remove |= m
        entry = {'step': self.step_count, 'event': 'prune', 'before': n0,
                 'removed': int(remove.sum()), 'removed_by': removed_by,
                 'matched': {k: int(m.sum()) for k, m in crit.items()}}
        if bool(remove.all()):
            entry.update(removed=0, removed_by={k: 0 for k in removed_by},
                         skipped='every Gaussian matched; nothing removed')
            log.warning('prune at step %d would remove all %d Gaussians; skipped (matched: %s)',
                        self.step_count, n0, entry['matched'])
        elif entry['removed']:
            if entry['removed'] > n0 // 2:
                log.warning('prune at step %d removes %d of %d Gaussians (matched: %s): check the '
                            'prune.* thresholds', self.step_count, entry['removed'], n0, entry['matched'])
            remove_gaussians(self.params, self.optimizers, ~remove, self.strategy_state)
        entry['after'] = self.num_gaussians
        entry['seconds'] = round(time.monotonic() - t0, 2)
        self.prune_log.append(entry)
        log.info('prune step %d: %d -> %d (%s)', self.step_count, n0, entry['after'],
                 ', '.join(f'{k} {v}' for k, v in removed_by.items()))

    @torch.no_grad()
    def _reset_opacity(self) -> None:
        """Opacities clamped to 2 x prune.min_opacity and their Adam moments zeroed, as
        gsplat's reset_opa: Gaussians the images don't support fade and are pruned."""
        p = self.cfg.prune
        value = 2.0 * (p.min_opacity if p.min_opacity is not None else 0.005)
        op = self.params['opacities']
        op.data.clamp_(max=math.log(value / (1.0 - value)))
        st = self.optimizers['opacities'].state.get(op, {})
        for k in ('exp_avg', 'exp_avg_sq'):
            if k in st:
                st[k].zero_()
        self.prune_log.append({'step': self.step_count, 'event': 'opacity_reset', 'value': value})
        log.info('opacity reset at step %d (to <= %.3f)', self.step_count, value)

    # ── checkpoints (online snapshots; staged NRP jobs) ──
    def save_checkpoint(self, path: Path) -> None:
        torch.save({
            'params': {k: v.detach().cpu() for k, v in self.params.items()},
            'optimizers': {k: o.state_dict() for k, o in self.optimizers.items()},
            'strategy_state': self.strategy_state,
            'step_count': self.step_count,
            'scene_scale': self.scene_scale,
            'gen_state': self.gen.get_state(),
            'perm': list(self._perm),            # rest of the current epoch's view order
            'config_sha256': self.cfg.sha256,
            'view_params': {k: getattr(self, f'{k}_deltas').detach().cpu()
                            for k in self.view_optimizers},
            'view_optimizers': {k: o.state_dict() for k, o in self.view_optimizers.items()},
            'capped': self.capped,
            'prune_log': self.prune_log,
        }, path)

    def load_checkpoint(self, path: Path) -> None:
        ck = torch.load(path, map_location=self.device, weights_only=False)
        if ck.get('config_sha256') != self.cfg.sha256:
            raise ValueError(f'{path} was written with a different config')
        self.scene_scale = ck['scene_scale']
        self.params = to_parameters(ck['params'], self.device)
        self._init_optimizers()
        for k, sd in ck['optimizers'].items():
            self.optimizers[k].load_state_dict(sd)
        self.strategy_state = ck['strategy_state']
        self.step_count = ck['step_count']
        self.gen.set_state(ck['gen_state'])
        self._perm = list(ck['perm'])
        self.capped = ck.get('capped', 0)
        self.prune_log = list(ck.get('prune_log', []))
        saved = ck.get('view_params', {})
        if set(saved) != set(self.view_optimizers):
            raise ValueError(f'{path}: per-view parameters {sorted(saved)} != {sorted(self.view_optimizers)}')
        for k, data in saved.items():
            p = getattr(self, f'{k}_deltas')
            if p.shape != data.shape:
                raise ValueError(f'{path}: {k} corrections for {data.shape[0]} views, '
                                 f'have {p.shape[0]}')
            with torch.no_grad():
                p.copy_(data.to(p.device))
            self.view_optimizers[k].load_state_dict(ck['view_optimizers'][k])
