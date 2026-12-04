"""The ONE training loop (design §3): `Trainer.step(n)` serves online cycles and
offline retrains; only the config differs.

Conventions follow gsplat's examples/simple_trainer.py (v1.5): one Adam per parameter,
means learning rate scaled by the scene size, strategy pre/post-backward hooks, SH
degree raised every `sh_degree_interval` steps.
"""

from __future__ import annotations

import dataclasses
import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence

import numpy as np
import torch

from gs_explore.core.config import Config, ConfigError
from gs_explore.core.gaussians import (_empty, activated, append_gaussians,
                                       backproject_rgbd, make_gaussians, remove_gaussians,
                                       to_parameters)
from gs_explore.core.geometry import drop_depth_edges, invert_pose
from gs_explore.core.metrics import ssim
from gs_explore.core.render import RenderFn, gsplat_render
from gs_explore.core.runpkg import Intrinsics, resize_image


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
    """Load frames of a RunPackage as TrainViews (optionally re-framed: T_fix @ T_world_cam)."""
    out = []
    for i in indices:
        T = pkg.frames[i].T_world_cam if T_fix is None else T_fix @ pkg.frames[i].T_world_cam
        out.append(make_view(pkg.load_rgb(i), pkg.load_depth_m(i), pkg.intrinsics, T,
                             cfg.camera.image_downscale, device, pkg.frames[i].stamp_ns))
    return out


@dataclass
class StepStats:
    iters: int = 0
    seconds: float = 0.0
    loss_mean: float = float('nan')
    hit_time_limit: bool = False
    num_gaussians: int = 0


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
    return cls(**s.params)


class Trainer:
    def __init__(self, cfg: Config, device, render_fn: Optional[RenderFn] = None,
                 total_iters: Optional[int] = None, generator: Optional[torch.Generator] = None):
        self.cfg = cfg
        self.device = torch.device(device)
        self.render_fn = render_fn or gsplat_render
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
        if self.scene_scale is None:
            centers = np.stack([v.T_np[:3, 3] for v in self.views])
            spread = np.linalg.norm(centers - centers.mean(0), axis=1).max()
            self.scene_scale = max(1.1 * float(spread), 1.0)
        m = self.cfg.model
        added = 0
        for v in views:
            mask = self._seed_mask(v)
            pts, cols, rads = backproject_rgbd(v.rgb_np, v.depth_np, v.K_np, v.T_np,
                                               m.init.pixel_stride, c.depth_min_m, c.depth_max_m,
                                               mask)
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
            new = make_gaussians(pts, cols, rads, m.sh_degree, m.init.opacity, self.device)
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
        if m.max_anisotropy is not None:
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

    # ── training ──
    def _means_lr(self) -> float:
        lr = self.cfg.train.lr
        base = lr.means * self.scene_scale
        if not self.total_iters:
            return base
        return base * lr.means_final_factor ** min(self.step_count / self.total_iters, 1.0)

    def _sample_view(self) -> TrainView:
        n = len(self.views)
        w = self.cfg.train.window
        if w is None:
            if not self._perm:
                self._perm = torch.randperm(n, generator=self.gen).tolist()
            return self.views[self._perm.pop()]
        if torch.rand(1, generator=self.gen).item() < w.random_fraction or n <= w.recent_keyframes:
            i = int(torch.randint(n, (1,), generator=self.gen).item())
        else:
            i = n - 1 - int(torch.randint(w.recent_keyframes, (1,), generator=self.gen).item())
        return self.views[i]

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

    def _loss(self, v: TrainView):
        t, mcfg = self.cfg.train, self.cfg.model
        sh_deg = min(self.step_count // t.sh_degree_interval, mcfg.sh_degree)
        need_depth = t.loss.lambda_depth > 0
        absgrad = bool(getattr(self.strategy, 'absgrad', False))
        renders, _, info = self.render(v.viewmat[None], v.K[None], v.width, v.height,
                                       sh_degree=sh_deg,
                                       render_mode='RGB+ED' if need_depth else 'RGB',
                                       absgrad=absgrad)
        rgb = renders[0, ..., :3]
        gt = v.rgb.float() / 255.0
        l1 = (rgb - gt).abs().mean()
        loss = (1 - t.loss.lambda_dssim) * l1 + t.loss.lambda_dssim * (1 - ssim(rgb, gt))
        if need_depth:
            valid = v.depth > 0
            if valid.any():
                loss = loss + t.loss.lambda_depth * (renders[0, ..., 3] - v.depth)[valid].abs().mean()
        if self.cfg.strategy.type == 'mcmc':
            s = self.cfg.strategy
            loss = (loss + s.opacity_reg * torch.sigmoid(self.params['opacities']).mean()
                    + s.scale_reg * torch.exp(self.params['scales']).mean())
        return loss, info

    def step(self, n: int, time_limit_s: Optional[float] = None,
             raise_on_timeout: bool = False) -> StepStats:
        if not self.views:
            raise RuntimeError('no keyframes: add_views() first')
        t0 = time.monotonic()
        stats = StepStats()
        total = 0.0
        for _ in range(n):
            if time_limit_s is not None and time.monotonic() - t0 > time_limit_s:
                if raise_on_timeout:
                    raise TrainingTimeout(f'wall-clock limit {time_limit_s:.0f}s hit after '
                                          f'{stats.iters} of {n} iterations')
                stats.hit_time_limit = True
                break
            v = self._sample_view()
            loss, info = self._loss(v)
            if self.cfg.strategy.type == 'default':
                self.strategy.step_pre_backward(self.params, self.optimizers,
                                                self.strategy_state, self.step_count, info)
            loss.backward()
            for opt in self.optimizers.values():
                opt.step()
                opt.zero_grad(set_to_none=True)
            means_lr = self._means_lr()
            self.optimizers['means'].param_groups[0]['lr'] = means_lr
            if self.cfg.strategy.type == 'default':
                self.strategy.step_post_backward(self.params, self.optimizers, self.strategy_state,
                                                 self.step_count, info, packed=self.cfg.train.packed)
            elif self.cfg.strategy.type == 'mcmc':
                self.strategy.step_post_backward(self.params, self.optimizers, self.strategy_state,
                                                 self.step_count, info, lr=means_lr)
            self._limit_shapes()
            self.step_count += 1
            stats.iters += 1
            total += float(loss.item())
        stats.seconds = time.monotonic() - t0
        stats.loss_mean = total / stats.iters if stats.iters else float('nan')
        stats.num_gaussians = self.num_gaussians
        return stats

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
