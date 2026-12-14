"""Config schema, loading and validation (docs/3dgs_design.md §8).

One YAML per mode (`online`, `offline`). Loading is strict: unknown keys, wrong types
and sections missing for the mode are errors, so a typo can't silently fall back to a
default. Strings may reference environment variables as ${NAME}; an unset variable is
an error. Paths never live in configs; they come from the command line.

The sha256 of the file's bytes is the config's identity: it is written next to every
result, and results with different hashes are never compared.
"""

from __future__ import annotations

import dataclasses
import hashlib
import os
import re
import types
import typing
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional, Union

import yaml

SCHEMA_VERSION = 1
MODES = ('online', 'offline')


class ConfigError(ValueError):
    """Raised for any invalid config: the message names the offending key."""


# ── Sections ───────────────────────────────────────────────────────────────────

@dataclass
class DevicesCfg:
    train: str = 'cuda:0'
    score: Optional[str] = None          # online only; None = same as train


@dataclass
class CameraCfg:
    depth_scale: float = 0.001           # 16UC1 millimeters -> meters
    depth_min_m: float = 0.3
    depth_max_m: float = 6.0
    image_downscale: int = 1
    # Drop depth pixels at depth discontinuities (stereo "flying pixels" between a foreground
    # edge and the background): 3x3 depth range > this fraction of the depth. None = keep all.
    depth_edge_rel: Optional[float] = None


@dataclass
class KeyframeCfg:
    """The one keyframe rule (core/keyframes.py), shared by both modes and all arms."""
    min_translation_m: float = 0.15
    min_rotation_rad: float = 0.20
    min_laplacian_var: Optional[float] = None   # reject blurrier frames; None = off


@dataclass
class InitCfg:
    source: str = 'depth'
    pixel_stride: int = 8
    opacity: float = 0.1
    # Seed new Gaussians only where the map doesn't explain the new keyframe yet (rendered
    # opacity below seed_mask_alpha, or the rendered surface more than seed_mask_depth_rel
    # x depth behind the observed one). None = seed every sampled pixel.
    seed_mask_alpha: Optional[float] = None
    seed_mask_depth_rel: Optional[float] = None


@dataclass
class ModelCfg:
    # 3dgs: gsplat.rasterization. 2dgs: gsplat.rasterization_2dgs (flat surfels, normal and
    # distortion losses, DefaultStrategy; offline only). Recorded in model.json next to the PLY.
    type: str = '3dgs'
    # classic | antialiased (gsplat's rasterize_mode, Mip-Splatting's 2D filter; 3dgs only).
    # A splat is rendered with the mode it was trained with (model.json), everywhere.
    rasterize_mode: str = 'classic'
    sh_degree: int = 0
    init: InitCfg = field(default_factory=InitCfg)
    max_gaussians: int = 1_000_000
    # At max_gaussians, remove Gaussians fainter than this (faintest first) to make room for
    # a new keyframe's seeds. None = new seeds beyond the cap are dropped.
    prune_opacity: Optional[float] = None
    # Shape limits, enforced after every step: no axis longer than max_scale_m, and the
    # longest axis at most max_anisotropy x the middle one (no needles; flat discs are fine).
    max_scale_m: Optional[float] = None
    max_anisotropy: Optional[float] = None


@dataclass
class StrategyCfg:
    type: str = 'mcmc'                   # mcmc | default | none
    params: dict = field(default_factory=dict)   # passed to gsplat's strategy dataclass
    opacity_reg: float = 0.01            # MCMC regularizers (ignored otherwise)
    scale_reg: float = 0.01


@dataclass
class LrCfg:
    means: float = 1.6e-4                # multiplied by the scene scale
    means_final_factor: float = 0.01     # offline exponential decay target; online: constant
    scales: float = 5e-3
    quats: float = 1e-3
    opacities: float = 5e-2
    sh0: float = 2.5e-3
    shN: float = 1.25e-4


@dataclass
class LossCfg:
    lambda_dssim: float = 0.2
    lambda_depth: float = 0.0
    # 2DGS only (ignored for 3dgs); defaults from gsplat v1.5.3 examples/simple_trainer_2dgs.py.
    lambda_normal: float = 0.05          # rendered normal vs normal of the rendered depth
    normal_start_iter: int = 7000
    lambda_dist: float = 0.01            # depth distortion (surfels along a ray concentrate)
    dist_start_iter: int = 3000


@dataclass
class WindowCfg:
    recent_keyframes: int = 20
    random_fraction: float = 0.5


@dataclass
class TrainCfg:
    iters: Optional[int] = None                  # offline: fixed budget
    wall_clock_limit_s: Optional[float] = None   # offline: exceeding it FAILS the run
    iters_per_cycle: Optional[int] = None        # online
    cycle_time_limit_s: Optional[float] = None   # online: cycle stops early, logged
    window: Optional[WindowCfg] = None           # online keyframe sampling
    scene_scale: Union[str, float] = 'auto'      # 'auto' (from camera spread) or meters
    sh_degree_interval: int = 1000
    packed: bool = False
    deterministic: bool = True
    # Offline only. A learnable SE(3) correction per training keyframe (gsplat
    # simple_trainer's CameraOptModule: Adam, lr decayed to 0.01x, weight decay as regularizer).
    pose_opt: bool = False
    pose_opt_lr: float = 1e-5
    pose_opt_reg: float = 1e-6
    # Offline only. none | affine: a learnable 3x3 + bias colour transform per training
    # keyframe applied to the render in the loss (exposure / white balance), never at test
    # time. Optimized like gsplat's bilateral grid (a 1x1x1 grid is exactly this transform:
    # lr warm-up over 1000 steps, then decay to 0.01x); appearance_reg pulls it to identity.
    appearance: str = 'none'
    appearance_lr: float = 2e-3
    appearance_reg: float = 0.01
    loss: LossCfg = field(default_factory=LossCfg)
    lr: LrCfg = field(default_factory=LrCfg)


@dataclass
class FlattenCfg:
    """Surface-aligned Gaussians (3dgs only; trainer._flatten_terms). Off by default.

    loss_flat  = weight * mean_i min_k exp(s_ik)                       (meters)
    loss_aniso = aniso_weight * mean_i relu(max_k exp(s_ik) / mid_k exp(s_ik) - aniso_ratio)

    Magnitudes: indoor seeds start at ~0.5-3 cm per axis, so with weight 100 loss_flat
    starts near 0.5-3, about 5-10x the photometric loss (~0.1-0.3), and fades on its own
    as the thinnest axis shrinks (1 mm -> 0.1). Its gradient wrt the log-scale is
    exp(s_min), so it vanishes as the axis flattens: no clamp needed."""
    enabled: bool = False
    weight: float = 100.0
    aniso_weight: float = 10.0
    aniso_ratio: float = 10.0


@dataclass
class DepthSupCfg:
    """L1 between rendered (expected) depth and the GLIM map (map.ply) projected into each
    training keyframe with a z-buffer, valid LiDAR pixels only. Offline only. Off by default."""
    enabled: bool = False
    weight: float = 0.1
    point_size_m: float = 0.05          # map points are splatted this wide (export.map_voxel_m)
    max_splat_px: int = 4               # cap on a point's footprint radius in pixels
    max_depth_m: float = 20.0


@dataclass
class PruneCfg:
    """Extra pruning every `every` steps (trainer._prune). Offline only. Off by default.
    A criterion set to null is skipped."""
    enabled: bool = False
    every: int = 1000
    start_iter: int = 1000
    stop_iter: Optional[int] = None     # None = to the end of training
    min_opacity: Optional[float] = 0.01                 # a) opacity below
    min_views: Optional[int] = 3                        # b) contributes to fewer training views
    # visible in a view = summed blending weight (alpha * T over all pixels) >= this
    visibility_min_weight: float = 0.1
    visibility_batch: int = 4           # training views rendered per gsplat call
    max_world_scale: Optional[float] = 0.05             # c) longest axis > this x scene scale
    max_aniso: Optional[float] = 20.0                   # d) longest / middle axis above
    lidar_floaters: bool = False                        # e) farther than lidar_dist from map.ply
    lidar_dist: float = 0.15
    # Opacity reset to 2 x min_opacity (gsplat's DefaultStrategy convention), for strategies
    # without one (mcmc, none). strategy default already resets (strategy.params.reset_every).
    opacity_reset_every: Optional[int] = 3000


@dataclass
class ProxyCfg:
    """Per-voxel directional view counts (core/proxy.py): the no-GPU fallback."""
    voxel_m: float = 0.10
    saturation_views: float = 3.0        # u = exp(-views / this)
    depth_stride: int = 8
    unseen_pixel_value: float = 0.0      # 0 = only mapped surfaces count, like GauSS-MI
    max_footprint_px: int = 3            # voxel splat radius cap when scoring


@dataclass
class UncertaintyCfg:
    """What drives goal selection. gaussmi: GauSS-MI-style reliability on the live splat
    (core/uncertainty.py; defaults are the authors' code). proxy: view counts (no GPU)."""
    method: str = 'gaussmi'              # gaussmi | proxy
    log_proxy: bool = False              # gaussmi: also score every candidate with the proxy
    proxy: ProxyCfg = field(default_factory=ProxyCfg)
    lambda_L: float = 1.7
    lambda_T: float = 10.0               # paper Table II says 7.0; released code uses 10.0
    loss_rgb_weight: float = 0.95        # lambda_c in Eq 9
    min_loss: float = 1e-4               # floor on lambda_L * L before the log
    logodds_clip: float = 10.0
    touch_min_weight: float = 5.0        # min summed blending weight for an update
    render_downscale: int = 4            # candidate rendering resolution divisor
    done_prob: float = 0.7               # tau
    done_fraction: float = 0.75          # phi
    done_smoothing: float = 0.95


@dataclass
class PlannerCfg:
    publish_goals: bool = True           # false in the frontier arm: score and log only
    grid_resolution_m: float = 0.05
    grid_extent_m: float = 30.0          # square grid side, centered on the first pose
    obstacle_band_m: list = field(default_factory=lambda: [0.05, 0.6])   # above base z
    depth_stride: int = 8                # depth pixels per grid ray (each direction)
    footprint_inflation_m: float = 0.35
    candidate_spacing_m: float = 0.5
    headings: int = 8
    min_goal_separation_m: float = 0.7
    max_candidates: int = 400
    score_batch: int = 16                # candidate views rendered per gsplat call
    info_weight: float = 1.0             # w_I
    distance_weight: float = 0.0         # w_J, per meter of path


@dataclass
class MissionCfg:
    time_budget_s: float = 600.0
    max_cycles: Optional[int] = None


@dataclass
class OnlineCfg:
    snapshot_every_cycles: int = 5
    settle_s: float = 1.0                # after arriving: wait for the last GLIM-posed keyframes
    goal_timeout_s: float = 90.0         # cancel a Nav2 goal that takes longer
    shadow_period_s: float = 20.0        # publish_goals false: one cycle per this many seconds
    max_idle_cycles: int = 3             # end after this many cycles in a row without a goal


@dataclass
class ReplayCfg:
    cycle_period_s: float = 30.0         # recorded seconds between planning cycles


@dataclass
class RosCfg:
    """Topics and frames of the onboard node (gs_explore/ros/explorer_node.py)."""
    keyframe_color: str = '/keyframe/color'
    keyframe_depth: str = '/keyframe/depth'
    keyframe_pose: str = '/keyframe/pose'
    keyframe_camera_info: str = '/keyframe/camera_info'
    mission_topic: str = '/mission/control'      # 'start' / 'end', as for frontier_explorer
    state_topic: str = '/mission/state'
    goal_topic: str = '/exploration/viewpoint_goal'   # PoseStamped (nav_frame): RViz + bag
    cycle_topic: str = '/gs_explore/cycle'       # std_msgs/String, one JSON Decision per cycle
    nav_action: str = 'navigate_to_pose'
    nav_frame: str = 'map'                       # Nav2's frame (slam_toolbox)
    world_frame: str = 'glim_map'                # keyframe poses and the planning map
    base_frame: str = 'base_link'
    camera_frame: str = 'oakd_camera_optical_frame'


@dataclass
class ExportCfg:
    color_topic: str = '/oakd/color/image_raw'
    depth_topic: str = '/oakd/depth/image_raw'
    camera_info_topic: str = '/oakd/color/camera_info'
    lidar_topic: str = '/livox/lidar'
    mission_topic: str = '/mission/control'
    decision_topic: str = '/gs_explore/cycle'   # onboard planner decisions -> decisions.jsonl
    lidar_frame: str = 'livox_frame'     # GLIM's lidar is this physical sensor
    base_frame: str = 'base_link'
    max_pose_gap_s: float = 0.15
    rgb_format: str = 'png'              # png (lossless) | jpg
    map_every_n_scans: int = 5
    map_voxel_m: float = 0.05
    lidar_min_range_m: float = 0.3
    lidar_max_range_m: float = 20.0


@dataclass
class AlignCfg:
    voxel_m: float = 0.05
    max_correspondence_m: float = 0.3
    iterations: int = 60
    normal_neighbors: int = 20
    min_fitness: float = 0.6
    max_rmse_m: float = 0.05


@dataclass
class HeldoutCfg:
    min_translation_m: float = 0.3
    min_rotation_rad: float = 0.3
    max_views: int = 80
    min_laplacian_var: Optional[float] = None


@dataclass
class CoverageCfg:
    voxel_m: float = 0.05
    surface_dist_m: float = 0.05
    min_opacity: float = 0.5
    depth_stride: int = 8                # depth pixels per observed-coverage sample
    room_bounds: Optional[list] = None   # [xmin, ymin, zmin, xmax, ymax, zmax], held-out frame


@dataclass
class EvalCfg:
    heldout: HeldoutCfg = field(default_factory=HeldoutCfg)
    pose_refine_iters: int = 200
    pose_refine_lr: float = 1e-3
    metrics: list = field(default_factory=lambda: ['psnr', 'ssim', 'lpips'])
    lpips_net: str = 'alex'
    coverage: CoverageCfg = field(default_factory=CoverageCfg)
    save_renders: bool = False


@dataclass
class Config:
    schema_version: int
    mode: str
    seed: int = 0
    devices: DevicesCfg = field(default_factory=DevicesCfg)
    camera: CameraCfg = field(default_factory=CameraCfg)
    keyframes: KeyframeCfg = field(default_factory=KeyframeCfg)
    model: ModelCfg = field(default_factory=ModelCfg)
    strategy: StrategyCfg = field(default_factory=StrategyCfg)
    train: TrainCfg = field(default_factory=TrainCfg)
    # map-quality options (all off by default)
    flatten: FlattenCfg = field(default_factory=FlattenCfg)
    depth_sup: DepthSupCfg = field(default_factory=DepthSupCfg)
    prune: PruneCfg = field(default_factory=PruneCfg)
    # online
    uncertainty: Optional[UncertaintyCfg] = None
    planner: Optional[PlannerCfg] = None
    mission: Optional[MissionCfg] = None
    online: Optional[OnlineCfg] = None
    replay: Optional[ReplayCfg] = None
    ros: Optional[RosCfg] = None
    # offline
    export: Optional[ExportCfg] = None
    align: Optional[AlignCfg] = None
    eval: Optional[EvalCfg] = None
    # not from YAML
    source_path: Optional[str] = None
    sha256: Optional[str] = None

    def to_dict(self) -> dict:
        d = dataclasses.asdict(self)
        d.pop('source_path', None)
        d.pop('sha256', None)
        return d


_REQUIRED = {
    'online': ('uncertainty', 'planner', 'mission'),
    'offline': ('export', 'align', 'eval'),
}
_NOT_FROM_YAML = {'source_path', 'sha256'}


# ── Loading ────────────────────────────────────────────────────────────────────

_ENV_RE = re.compile(r'\$\{([A-Za-z_][A-Za-z0-9_]*)\}')


def _expand_env(value: Any, where: str) -> Any:
    if isinstance(value, str):
        def sub(m: re.Match) -> str:
            name = m.group(1)
            if name not in os.environ:
                raise ConfigError(f'{where}: environment variable ${{{name}}} is not set')
            return os.environ[name]
        return _ENV_RE.sub(sub, value)
    if isinstance(value, list):
        return [_expand_env(v, f'{where}[{i}]') for i, v in enumerate(value)]
    if isinstance(value, dict):
        return {k: _expand_env(v, f'{where}.{k}') for k, v in value.items()}
    return value


def _strip_optional(tp: Any) -> tuple[Any, bool]:
    origin = typing.get_origin(tp)
    if origin in (Union, types.UnionType):
        args = [a for a in typing.get_args(tp) if a is not type(None)]
        optional = len(args) < len(typing.get_args(tp))
        if len(args) == 1:
            return args[0], optional
        return Union[tuple(args)], optional
    return tp, False


def _coerce(value: Any, tp: Any, where: str) -> Any:
    tp, optional = _strip_optional(tp)
    if value is None:
        if optional:
            return None
        raise ConfigError(f'{where}: must not be null')
    if dataclasses.is_dataclass(tp):
        return _build(tp, value, where)
    origin = typing.get_origin(tp)
    if origin is Union:                       # e.g. Union[str, float]
        for arg in typing.get_args(tp):
            try:
                return _coerce(value, arg, where)
            except ConfigError:
                continue
        raise ConfigError(f'{where}: {value!r} does not match {tp}')
    if tp is bool:
        if not isinstance(value, bool):
            raise ConfigError(f'{where}: expected true/false, got {value!r}')
        return value
    if tp is int:
        if isinstance(value, bool) or not isinstance(value, int):
            raise ConfigError(f'{where}: expected an integer, got {value!r}')
        return value
    if tp is float:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ConfigError(f'{where}: expected a number, got {value!r}')
        return float(value)
    if tp is str:
        if not isinstance(value, str):
            raise ConfigError(f'{where}: expected a string, got {value!r}')
        return value
    if tp in (list, dict) or origin in (list, dict):
        base = origin or tp
        if not isinstance(value, base):
            raise ConfigError(f'{where}: expected a {base.__name__}, got {value!r}')
        return value
    raise ConfigError(f'{where}: unsupported type {tp}')  # pragma: no cover


def _build(cls: type, data: Any, where: str) -> Any:
    if not isinstance(data, dict):
        raise ConfigError(f'{where}: expected a mapping, got {data!r}')
    hints = typing.get_type_hints(cls)
    names = {f.name for f in dataclasses.fields(cls)} - _NOT_FROM_YAML
    unknown = sorted(set(data) - names)
    if unknown:
        raise ConfigError(f'{where}: unknown key(s) {unknown}; valid: {sorted(names)}')
    kwargs = {}
    for f in dataclasses.fields(cls):
        if f.name in data:
            kwargs[f.name] = _coerce(data[f.name], hints[f.name], f'{where}.{f.name}')
        elif f.default is dataclasses.MISSING and f.default_factory is dataclasses.MISSING:
            raise ConfigError(f'{where}: missing required key {f.name!r}')
    return cls(**kwargs)


def _validate(cfg: Config) -> None:
    if cfg.schema_version != SCHEMA_VERSION:
        raise ConfigError(f'schema_version {cfg.schema_version} != supported {SCHEMA_VERSION}')
    if cfg.mode not in MODES:
        raise ConfigError(f'mode must be one of {MODES}, got {cfg.mode!r}')
    for section in _REQUIRED[cfg.mode]:
        if getattr(cfg, section) is None:
            raise ConfigError(f'mode {cfg.mode!r} requires section {section!r}')
    t = cfg.train
    if cfg.mode == 'offline':
        if not t.iters or t.iters <= 0:
            raise ConfigError('offline mode requires train.iters > 0')
        if t.wall_clock_limit_s is None:
            raise ConfigError('offline mode requires train.wall_clock_limit_s')
    elif cfg.uncertainty is not None and cfg.uncertainty.method == 'gaussmi':
        if not t.iters_per_cycle or t.iters_per_cycle <= 0:
            raise ConfigError('online mode with uncertainty.method gaussmi requires '
                              'train.iters_per_cycle > 0')
    if isinstance(t.scene_scale, str) and t.scene_scale != 'auto':
        raise ConfigError("train.scene_scale must be 'auto' or a number")
    if cfg.strategy.type not in ('mcmc', 'default', 'none'):
        raise ConfigError("strategy.type must be 'mcmc', 'default' or 'none'")
    _validate_quality_options(cfg)
    _validate_map_options(cfg)
    if cfg.model.sh_degree < 0 or cfg.model.sh_degree > 4:
        raise ConfigError('model.sh_degree must be in 0..4')
    if cfg.camera.image_downscale < 1:
        raise ConfigError('camera.image_downscale must be >= 1')
    for where, v, lo, hi in (('camera.depth_edge_rel', cfg.camera.depth_edge_rel, 0.0, None),
                             ('model.init.seed_mask_alpha', cfg.model.init.seed_mask_alpha, 0.0, 1.0),
                             ('model.init.seed_mask_depth_rel', cfg.model.init.seed_mask_depth_rel, 0.0, None),
                             ('model.prune_opacity', cfg.model.prune_opacity, 0.0, 1.0),
                             ('model.max_scale_m', cfg.model.max_scale_m, 0.0, None),
                             ('model.max_anisotropy', cfg.model.max_anisotropy, 1.0, None)):
        if v is not None and (v <= lo or (hi is not None and v > hi)):
            raise ConfigError(f'{where} must be > {lo}' + (f' and <= {hi}' if hi is not None else ''))
    if cfg.model.init.seed_mask_depth_rel is not None and cfg.model.init.seed_mask_alpha is None:
        raise ConfigError('model.init.seed_mask_depth_rel needs seed_mask_alpha')
    if cfg.uncertainty is not None:
        u = cfg.uncertainty
        if u.method not in ('gaussmi', 'proxy'):
            raise ConfigError("uncertainty.method must be 'gaussmi' or 'proxy'")
        if u.proxy.voxel_m <= 0 or u.proxy.saturation_views <= 0 or u.proxy.depth_stride < 1:
            raise ConfigError('uncertainty.proxy: voxel_m and saturation_views must be > 0, '
                              'depth_stride >= 1')
    if cfg.planner is not None and len(cfg.planner.obstacle_band_m) != 2:
        raise ConfigError('planner.obstacle_band_m must be [low, high]')
    if cfg.eval is not None:
        bad = set(cfg.eval.metrics) - {'psnr', 'ssim', 'lpips'}
        if bad:
            raise ConfigError(f'eval.metrics: unknown {sorted(bad)}')
        rb = cfg.eval.coverage.room_bounds
        if rb is not None and len(rb) != 6:
            raise ConfigError('eval.coverage.room_bounds must have 6 numbers')
    if cfg.export is not None and cfg.export.rgb_format not in ('png', 'jpg'):
        raise ConfigError("export.rgb_format must be 'png' or 'jpg'")


def _validate_quality_options(cfg: Config) -> None:
    """model.type / rasterize_mode, train.pose_opt / appearance: offline-only splat options."""
    m, t = cfg.model, cfg.train
    if m.type not in ('3dgs', '2dgs'):
        raise ConfigError("model.type must be '3dgs' or '2dgs'")
    if m.rasterize_mode not in ('classic', 'antialiased'):
        raise ConfigError("model.rasterize_mode must be 'classic' or 'antialiased'")
    if t.appearance not in ('none', 'affine'):
        raise ConfigError("train.appearance must be 'none' or 'affine'")
    for where, v in (('train.pose_opt_lr', t.pose_opt_lr), ('train.pose_opt_reg', t.pose_opt_reg),
                     ('train.appearance_lr', t.appearance_lr),
                     ('train.appearance_reg', t.appearance_reg),
                     ('train.loss.lambda_normal', t.loss.lambda_normal),
                     ('train.loss.lambda_dist', t.loss.lambda_dist)):
        if v < 0:
            raise ConfigError(f'{where} must be >= 0')
    if cfg.mode == 'online':
        # GauSS-MI (core/uncertainty.py), the planner and the live mapper are 3DGS, classic
        # rasterization, fixed keyframe poses and raw colours.
        for where, v, ok in (('model.type', m.type, '3dgs'),
                             ('model.rasterize_mode', m.rasterize_mode, 'classic'),
                             ('train.pose_opt', t.pose_opt, False),
                             ('train.appearance', t.appearance, 'none')):
            if v != ok:
                raise ConfigError(f'{where}: {v!r} is offline-only (online mode needs {ok!r})')
    if m.type == '2dgs':
        if m.rasterize_mode != 'classic':
            raise ConfigError('model.rasterize_mode antialiased is 3dgs only '
                              '(gsplat.rasterization_2dgs has no rasterize_mode)')
        if cfg.strategy.type == 'mcmc':
            raise ConfigError("model.type 2dgs needs strategy.type 'default' (as gsplat's "
                              "simple_trainer_2dgs.py): MCMC's relocation and noise assume 3D Gaussians")
        key = cfg.strategy.params.get('key_for_gradient', 'gradient_2dgs')
        if key != 'gradient_2dgs':
            raise ConfigError("model.type 2dgs: strategy.params.key_for_gradient must be "
                              "'gradient_2dgs' (or omitted)")
    elif cfg.strategy.params.get('key_for_gradient', 'means2d') != 'means2d':
        raise ConfigError("strategy.params.key_for_gradient 'gradient_2dgs' needs model.type 2dgs")


def _validate_map_options(cfg: Config) -> None:
    """flatten / depth_sup / prune."""
    f, d, p = cfg.flatten, cfg.depth_sup, cfg.prune
    for where, v in (('flatten.weight', f.weight), ('flatten.aniso_weight', f.aniso_weight),
                     ('depth_sup.weight', d.weight)):
        if v < 0:
            raise ConfigError(f'{where} must be >= 0')
    if f.aniso_ratio < 1:
        raise ConfigError('flatten.aniso_ratio must be >= 1')
    if f.enabled and cfg.model.type == '2dgs':
        raise ConfigError('flatten is for model.type 3dgs (2DGS surfels are flat already)')
    if d.point_size_m <= 0 or d.max_splat_px < 0 or d.max_depth_m <= 0:
        raise ConfigError('depth_sup: point_size_m and max_depth_m must be > 0, max_splat_px >= 0')
    if p.every < 1 or p.start_iter < 0 or p.visibility_batch < 1 or p.lidar_dist <= 0:
        raise ConfigError('prune: every and visibility_batch must be >= 1, start_iter >= 0, '
                          'lidar_dist > 0')
    if p.stop_iter is not None and p.stop_iter < p.start_iter:
        raise ConfigError('prune.stop_iter must be >= prune.start_iter')
    for where, v, lo, hi in (('prune.min_opacity', p.min_opacity, 0.0, 0.5),
                             ('prune.max_world_scale', p.max_world_scale, 0.0, None),
                             ('prune.max_aniso', p.max_aniso, 1.0, None),
                             ('prune.opacity_reset_every', p.opacity_reset_every, 0, None)):
        if v is not None and (v <= lo or (hi is not None and v >= hi)):
            raise ConfigError(f'{where} must be > {lo}' + (f' and < {hi}' if hi is not None else ''))
    if p.min_views is not None and p.min_views < 1:
        raise ConfigError('prune.min_views must be >= 1')
    if p.visibility_min_weight <= 0:
        raise ConfigError('prune.visibility_min_weight must be > 0')
    if cfg.mode == 'online':
        # the run package's map.ply and every training view are offline-only inputs
        for where, on in (('depth_sup.enabled', d.enabled), ('prune.enabled', p.enabled)):
            if on:
                raise ConfigError(f'{where} is offline-only')


def load_config(path: Union[str, Path], expect_mode: Optional[str] = None) -> Config:
    """Load, validate and fingerprint a config file."""
    path = Path(path)
    raw = path.read_bytes()
    try:
        data = yaml.safe_load(raw)
    except yaml.YAMLError as exc:
        raise ConfigError(f'{path}: invalid YAML: {exc}') from exc
    data = _expand_env(data, 'config')
    cfg = _build(Config, data, 'config')
    _validate(cfg)
    if expect_mode is not None and cfg.mode != expect_mode:
        raise ConfigError(f'{path}: expected mode {expect_mode!r}, got {cfg.mode!r}')
    cfg.source_path = str(path)
    cfg.sha256 = hashlib.sha256(raw).hexdigest()
    return cfg
