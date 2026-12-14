"""Evaluate a trained splat as a MAP (`gs-explore eval-map`, or python -m gs_explore.offline.eval_map).

Headless (matplotlib Agg, no prompts): meant for batch jobs. Inputs: a splat from
`gs-explore train` (its directory, point_cloud.ply or checkpoint.pt), the run package it
was trained on, and the GLIM point cloud (default: the package's map.ply; any .ply/.pcd
in the same world frame, e.g. from the GLIM dump).

The keyframes and the held-out split are recomputed exactly as `train` made them (same
config, same --holdout-every, read from the splat's metrics.json when present). Training
poses come from the splat's cameras.json when it matches (train.pose_opt corrections),
else from GLIM.

Writes to --out:
  metrics.json / metrics.md
    photometric   held-out views: PSNR / SSIM raw and colour-corrected (and pose-refined
                  if eval.pose_refine_iters > 0, as `train` reports them), LPIPS (raw)
    depth         held-out views: AbsRel / RMSE of the rendered expected depth against the
                  GLIM map projected into the view (core/lidar.py); pixels with LiDAR depth
                  and rendered opacity > 0.5; `lidar_pixels_covered` = share of LiDAR pixels
                  the splat covers at all
    geometry      Gaussian means with opacity > --min-opacity vs the LiDAR points: chamfer,
                  accuracy, completeness, precision / recall / F-score at 5 and 10 cm,
                  against (a) the whole map and (b) `geometry_visible`: only map points some
                  keyframe actually saw (z-buffered, within camera.depth_max_m) -- the
                  fair one for completeness, since the Mid-360 sees 360 degrees
    gaussians     count, % seen in < 3 training views, and histograms (bins + counts) of
                  view count, opacity, max scale, anisotropy (max/mid) and flatness (min/max)
  figures/
    topdown_overlay.png       Gaussian means (red) over the GLIM cloud (blue), top-down:
                              doubled walls / drift show as parallel red and blue lines
    side_overlay.png          the same from the side (x-z and y-z)
    topdown_render.png        top-down render of the splat (below --topdown-max-z) with the
                              training (green) and held-out (orange) camera frustums
    topdown_view_count.png    Gaussian means coloured by training-view count (floaters:
                              dark, few views)
    histograms.png
  renders/                    held-out ground truth | render [| refined] (as `train`)

Caveats: precision at 5 cm is limited by the map's own spacing (export.map_voxel_m, 5 cm by
default); the map has no points where the LiDAR never looked (the floor next to the rover),
so Gaussians there count as inaccurate in (a) and (b) alike.
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import sys
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np

from gs_explore.core.config import Config

log = logging.getLogger(__name__)

HIST_BINS = 40
TOPDOWN_PX = 1600          # longer side of topdown_render.png


# ── loading ─────────────────────────────────────────────────────────────────────

def load_splat(path: Path, cfg: Config, device, render_fn=None):
    """(SplatRenderer, splat directory or None). A directory means its point_cloud.ply."""
    import torch

    from gs_explore.core.gaussians import load_ply, to_parameters
    from gs_explore.core.render import ModelSpec, read_model_spec
    from gs_explore.offline.nerfstudio import SplatRenderer

    path = Path(path)
    if path.is_dir():
        path = path / 'point_cloud.ply'
    if not path.is_file():
        raise FileNotFoundError(f'{path}: no splat')
    if path.suffix == '.pt':
        ck = torch.load(path, map_location=device, weights_only=False)
        params, spec = to_parameters(ck['params'], device), ModelSpec.from_cfg(cfg)
    else:
        params, spec = load_ply(path, device), read_model_spec(path)
    return SplatRenderer(params, spec, render_fn), path.parent


def split_keyframes(cfg: Config, run, holdout_every: int) -> Tuple[List[int], List[int]]:
    """(train, test) frame indices, exactly as `gs-explore train` chose them."""
    from gs_explore.core.keyframes import (KeyframeSelector, laplacian_variance,
                                           select_keyframes, split_holdout)

    sel = KeyframeSelector.from_cfg(cfg.keyframes)
    sharp = ([laplacian_variance(run.load_rgb(i)) for i in range(len(run.frames))]
             if sel.needs_sharpness else None)
    return split_holdout(select_keyframes(run.poses(), sel, sharp), holdout_every)


def resolve_holdout(splat_dir: Optional[Path], cli_value: Optional[int]) -> int:
    recorded = None
    if splat_dir is not None and (splat_dir / 'metrics.json').is_file():
        recorded = json.loads((splat_dir / 'metrics.json').read_text()).get('holdout_every')
    if recorded is not None and cli_value is not None and int(recorded) != cli_value:
        raise ValueError(f'--holdout-every {cli_value} but the splat was trained with '
                         f'{recorded} (its metrics.json)')
    return int(recorded if recorded is not None else (cli_value if cli_value is not None else 8))


def train_poses(splat_dir: Optional[Path], run, train_idx: List[int]) -> List[np.ndarray]:
    """cameras.json's poses (pose_opt corrections included) if it matches, else GLIM's."""
    glim = [run.frames[i].T_world_cam for i in train_idx]
    path = None if splat_dir is None else splat_dir / 'cameras.json'
    if path is not None and path.is_file():
        cams = json.loads(path.read_text())
        if len(cams) == len(train_idx) and all(
                int(c['stamp_ns']) == run.frames[i].stamp_ns for c, i in zip(cams, train_idx)):
            return [np.asarray(c['T_world_cam'], dtype=np.float64) for c in cams]
        log.warning('%s does not match the training keyframes; using GLIM poses', path)
    return glim


# ── metrics ─────────────────────────────────────────────────────────────────────

def heldout_depth(splat, views, lidar_pts: np.ndarray, cfg: Config) -> dict:
    """Rendered expected depth vs projected LiDAR depth over all held-out views, pooled."""
    import torch

    from gs_explore.core.lidar import lidar_depth_for
    from gs_explore.core.metrics import depth_errors

    preds, gts, covered, lidar_px = [], [], 0, 0
    per_view = []
    for v in views:
        gt = (v.lidar_depth.cpu().numpy() if v.lidar_depth is not None
              else lidar_depth_for(lidar_pts, v.K_np, v.T_np, v.width, v.height, cfg.depth_sup))
        with torch.no_grad():
            out, alpha, _ = splat.render(v.viewmat[None], v.K[None], v.width, v.height,
                                         render_mode='RGB+ED')
        d = out[0, ..., 3].cpu().numpy()
        a = alpha[0, ..., 0].cpu().numpy()
        has = gt > 0
        ok = has & (a > 0.5) & (d > 0)
        lidar_px += int(has.sum())
        covered += int(ok.sum())
        preds.append(d[ok])
        gts.append(gt[ok])
        per_view.append({'stamp_ns': v.stamp_ns, **depth_errors(d[ok], gt[ok])})
    res = depth_errors(np.concatenate(preds) if preds else np.zeros(0),
                       np.concatenate(gts) if gts else np.zeros(0))
    res['lidar_pixels_covered'] = covered / lidar_px if lidar_px else None
    res['per_view'] = per_view
    return res


def visible_reference(lidar_pts: np.ndarray, run, frame_idx: List[int], cfg: Config,
                      max_frames: int = 400) -> np.ndarray:
    """Map points that at least one of the keyframes saw (z-buffered, within depth_max_m)."""
    from gs_explore.core.keyframes import evenly_subsample
    from gs_explore.core.lidar import visible_points

    intr = run.intrinsics.scaled(cfg.camera.image_downscale)
    K = intr.K()
    seen = np.zeros(len(lidar_pts), dtype=bool)
    for i in evenly_subsample(frame_idx, max_frames):
        seen |= visible_points(lidar_pts, K, run.frames[i].T_world_cam, intr.width, intr.height,
                               cfg.depth_sup.point_size_m, cfg.depth_sup.max_splat_px,
                               cfg.camera.depth_min_m, cfg.camera.depth_max_m)
    return lidar_pts[seen]


def _hist(values: np.ndarray, log10: bool = False, bins=HIST_BINS, rng=None) -> dict:
    v = np.asarray(values, dtype=np.float64)
    v = v[np.isfinite(v)]
    if log10:
        v = np.log10(np.clip(v, 1e-12, None))
    if len(v) == 0:
        return {'log10': log10, 'edges': [], 'counts': []}
    counts, edges = np.histogram(v, bins=bins, range=rng)
    pct = np.percentile(v, [5, 50, 95])
    if log10:
        pct = 10 ** pct
    return {'log10': log10, 'edges': edges.tolist(), 'counts': counts.tolist(),
            'p5': float(pct[0]), 'median': float(pct[1]), 'p95': float(pct[2])}


def gaussian_stats(splat, view_counts: np.ndarray, max_radius: Optional[np.ndarray],
                   min_opacity: float) -> Tuple[dict, dict]:
    """(summary for metrics.json, raw arrays for the figures)."""
    import torch

    p = splat.params
    with torch.no_grad():
        s = torch.sort(torch.exp(p['scales']), dim=-1).values.cpu().numpy()
        op = torch.sigmoid(p['opacities']).cpu().numpy()
    if splat.spec.type == '2dgs':          # only the two rendered axes
        s2 = np.sort(np.exp(p['scales'].detach().cpu().numpy()[:, :2]), axis=1)
        aniso = s2[:, 1] / np.maximum(s2[:, 0], 1e-12)
        flat = np.zeros(len(s2))
        max_scale = s2[:, 1]
    else:
        aniso = s[:, 2] / np.maximum(s[:, 1], 1e-12)
        flat = s[:, 0] / np.maximum(s[:, 2], 1e-12)
        max_scale = s[:, 2]
    n = len(op)
    opaque = op > min_opacity
    vc = view_counts
    top = int(min(max(vc.max(initial=0), 1), 60))
    summary = {
        'count': n, 'count_opaque': int(opaque.sum()),
        'pct_seen_lt3_views': 100.0 * float(np.mean(vc < 3)) if n else None,
        'pct_seen_lt3_views_opaque': 100.0 * float(np.mean(vc[opaque] < 3)) if opaque.any() else None,
        'pct_unseen': 100.0 * float(np.mean(vc == 0)) if n else None,
        'hist': {
            'view_count': _hist(np.minimum(vc, top), bins=top + 1, rng=(-0.5, top + 0.5)),
            'opacity': _hist(op, bins=20, rng=(0.0, 1.0)),
            'max_scale_m': _hist(max_scale, log10=True),
            'anisotropy_max_mid': _hist(aniso, log10=True),
            'flatness_min_max': _hist(flat, log10=True) if splat.spec.type != '2dgs' else None,
        },
    }
    if max_radius is not None:
        summary['max_radius_px'] = _hist(max_radius, log10=False)
    arrays = {'view_count': vc, 'opacity': op, 'max_scale': max_scale, 'aniso': aniso,
              'flat': flat}
    return summary, arrays


# ── figures ─────────────────────────────────────────────────────────────────────

def _plt():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    return plt


def _sub(pts: np.ndarray, n: int, seed: int = 0) -> np.ndarray:
    if len(pts) <= n:
        return pts
    return pts[np.random.default_rng(seed).choice(len(pts), n, replace=False)]


def fig_overlays(means: np.ndarray, lidar: np.ndarray, out: Path, max_pts: int = 300_000) -> None:
    plt = _plt()
    g, l_ = _sub(means, max_pts), _sub(lidar, max_pts, 1)
    fig, ax = plt.subplots(figsize=(10, 10))
    ax.scatter(l_[:, 0], l_[:, 1], s=0.2, c='tab:blue', alpha=0.5, linewidths=0, label='GLIM map')
    ax.scatter(g[:, 0], g[:, 1], s=0.2, c='tab:red', alpha=0.5, linewidths=0, label='Gaussian means')
    ax.set_aspect('equal')
    ax.set(xlabel='x (m)', ylabel='y (m)', title='Top-down: Gaussian means (red) vs GLIM map (blue)')
    ax.legend(markerscale=20, loc='upper right')
    fig.savefig(out / 'topdown_overlay.png', dpi=150, bbox_inches='tight')
    plt.close(fig)
    fig, axes = plt.subplots(2, 1, figsize=(12, 8))
    for ax, (a, name) in zip(axes, ((0, 'x'), (1, 'y'))):
        ax.scatter(l_[:, a], l_[:, 2], s=0.2, c='tab:blue', alpha=0.5, linewidths=0)
        ax.scatter(g[:, a], g[:, 2], s=0.2, c='tab:red', alpha=0.5, linewidths=0)
        ax.set_aspect('equal')
        ax.set(xlabel=f'{name} (m)', ylabel='z (m)', title=f'Side view ({name}-z): Gaussians red, GLIM blue')
    fig.savefig(out / 'side_overlay.png', dpi=150, bbox_inches='tight')
    plt.close(fig)


def fig_view_count(means: np.ndarray, counts: np.ndarray, out: Path, max_pts: int = 300_000) -> None:
    plt = _plt()
    idx = np.arange(len(means))
    if len(idx) > max_pts:
        idx = np.random.default_rng(0).choice(len(idx), max_pts, replace=False)
    idx = idx[np.argsort(-counts[idx], kind='stable')]        # few-view Gaussians drawn last
    fig, ax = plt.subplots(figsize=(11, 10))
    sc = ax.scatter(means[idx, 0], means[idx, 1], s=0.3, c=np.log10(1 + counts[idx]),
                    cmap='viridis', linewidths=0)
    cb = fig.colorbar(sc, ax=ax, shrink=0.8)
    ticks = [0, 1, 2, 3, 5, 10, 20, 50, 100, 200, 500]
    top = counts.max(initial=1)
    ticks = [t for t in ticks if t <= max(top, 1)]
    cb.set_ticks(np.log10(1 + np.array(ticks)))
    cb.set_ticklabels([str(t) for t in ticks])
    cb.set_label('training views the Gaussian is seen in')
    ax.set_aspect('equal')
    ax.set(xlabel='x (m)', ylabel='y (m)', title='Top-down, coloured by view count')
    fig.savefig(out / 'topdown_view_count.png', dpi=150, bbox_inches='tight')
    plt.close(fig)


def fig_histograms(arrays: dict, out: Path) -> None:
    plt = _plt()
    fig, axes = plt.subplots(2, 3, figsize=(15, 8))
    vc = arrays['view_count']
    top = int(min(max(vc.max(initial=0), 1), 60))
    axes[0, 0].hist(np.minimum(vc, top), bins=np.arange(top + 2) - 0.5)
    axes[0, 0].set(title=f'training views (>= {top} pooled)', yscale='log')
    axes[0, 1].hist(arrays['opacity'], bins=20, range=(0, 1))
    axes[0, 1].set(title='opacity', yscale='log')
    for ax, key, title in ((axes[0, 2], 'max_scale', 'max scale (m), log10'),
                           (axes[1, 0], 'aniso', 'anisotropy max/mid, log10'),
                           (axes[1, 1], 'flat', 'flatness min/max, log10')):
        v = arrays[key]
        v = v[np.isfinite(v) & (v > 0)]
        if len(v):
            ax.hist(np.log10(v), bins=HIST_BINS)
        ax.set(title=title, yscale='log')
    axes[1, 2].axis('off')
    fig.tight_layout()
    fig.savefig(out / 'histograms.png', dpi=120)
    plt.close(fig)


def fig_topdown_render(splat, train_T: List[np.ndarray], test_T: List[np.ndarray], K_cam: np.ndarray,
                       cam_size: Tuple[int, int], out: Path, max_z: Optional[float],
                       min_opacity: float, max_side: Optional[int] = None) -> None:
    """Top-down render (a pinhole camera 200 m up: near-orthographic, and works with both
    rasterizers) of the Gaussians below max_z, with camera frustums drawn on it."""
    import torch

    from gs_explore.core.runpkg import _cv2

    cv2 = _cv2()
    max_side = max_side or TOPDOWN_PX
    p = splat.params
    with torch.no_grad():
        means = p['means'].detach()
        op = torch.sigmoid(p['opacities'])
    centers = np.stack([T[:3, 3] for T in train_T + test_T])
    if max_z is None:
        max_z = float(centers[:, 2].mean()) + 1.5       # cut the ceiling, keep the walls
    keep = (means[:, 2] <= max_z) & (op > 0.01)
    if not bool(keep.any()):
        log.warning('no Gaussians below z=%.2f; skipping topdown_render.png', max_z)
        return
    m = means[keep].cpu().numpy()
    solid = m[(op[keep] > min_opacity).cpu().numpy()]
    ref = solid if len(solid) >= 100 else m
    lo = np.minimum(np.percentile(ref[:, :2], 1, axis=0), centers[:, :2].min(0)) - 0.5
    hi = np.maximum(np.percentile(ref[:, :2], 99, axis=0), centers[:, :2].max(0)) + 0.5
    ppm = max_side / float(max(hi - lo))                     # pixels per meter
    W, H = int(math.ceil((hi[0] - lo[0]) * ppm)), int(math.ceil((hi[1] - lo[1]) * ppm))
    c = (lo + hi) / 2
    height = 200.0
    top = max_z + height
    # optical axes: x = world +x, y = world -y, z = world -z (looking down)
    T_wc = np.eye(4)
    T_wc[:3, :3] = np.diag([1.0, -1.0, -1.0])
    T_wc[:3, 3] = [c[0], c[1], top]
    f = ppm * (top - float(np.median(m[:, 2])))
    K = np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.0]])
    dev = means.device
    sub = {k: v.detach()[keep] for k, v in p.items()}
    with torch.no_grad():
        img, _, _ = splat.render(torch.as_tensor(np.linalg.inv(T_wc), dtype=torch.float32, device=dev)[None],
                                 torch.as_tensor(K, dtype=torch.float32, device=dev)[None], W, H,
                                 params=sub)
    rgb = (img[0, ..., :3].clamp(0, 1).cpu().numpy() * 255).round().astype(np.uint8)
    bgr = np.ascontiguousarray(rgb[:, :, ::-1])

    def to_px(pw):
        return (int(round((pw[0] - c[0]) * ppm + W / 2)), int(round(-(pw[1] - c[1]) * ppm + H / 2)))

    w_cam, h_cam = cam_size
    corners = np.array([[0, 0], [w_cam, 0], [w_cam, h_cam], [0, h_cam]], dtype=np.float64)
    rays = np.stack([(corners[:, 0] - K_cam[0, 2]) / K_cam[0, 0],
                     (corners[:, 1] - K_cam[1, 2]) / K_cam[1, 1], np.ones(4)], 1) * 0.35
    for Ts, color in ((train_T, (60, 200, 60)), (test_T, (0, 140, 255))):
        for T in Ts:
            o = to_px(T[:3, 3])
            ends = [to_px(T[:3, :3] @ r + T[:3, 3]) for r in rays]
            for e in ends:
                cv2.line(bgr, o, e, color, 1, cv2.LINE_AA)
            for a, b in zip(ends, ends[1:] + ends[:1]):
                cv2.line(bgr, a, b, color, 1, cv2.LINE_AA)
    cv2.putText(bgr, f'z <= {max_z:.2f} m  |  1 m = {ppm:.0f} px  |  green: train  orange: held-out',
                (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.imwrite(str(out / 'topdown_render.png'), bgr)


# ── report ──────────────────────────────────────────────────────────────────────

def _f(v, nd=3):
    return '–' if v is None else (f'{v:.{nd}f}' if isinstance(v, float) else str(v))


def markdown(m: dict) -> str:
    ph, d, g, gv, gs = m['photometric'], m['depth'], m['geometry'], m['geometry_visible'], m['gaussians']
    rows = [
        ('PSNR (held-out, raw / colour-corrected)', f"{_f(ph.get('psnr_mean'), 2)} / {_f(ph.get('psnr_cc_mean'), 2)}"),
        ('SSIM (raw / cc)', f"{_f(ph.get('ssim_mean'))} / {_f(ph.get('ssim_cc_mean'))}"),
        ('LPIPS', _f(ph.get('lpips_mean'))),
        (f"headline ({ph.get('headline')})", _f(ph.get(ph.get('headline')), 2)),
        ('Depth AbsRel / RMSE (m) vs LiDAR', f"{_f(d['abs_rel'])} / {_f(d['rmse_m'])}"),
        ('LiDAR pixels covered by the splat', _f(d['lidar_pixels_covered'])),
    ]
    for name, geo in (('all map', g), ('camera-visible map', gv)):
        rows += [
            (f'Chamfer / acc / comp (m), {name}',
             f"{_f(geo['chamfer_m'])} / {_f(geo['accuracy_m'])} / {_f(geo['completeness_m'])}"),
            (f'P / R / F @5 cm, {name}',
             f"{_f(geo['precision_5cm'])} / {_f(geo['recall_5cm'])} / {_f(geo['fscore_5cm'])}"),
            (f'P / R / F @10 cm, {name}',
             f"{_f(geo['precision_10cm'])} / {_f(geo['recall_10cm'])} / {_f(geo['fscore_10cm'])}"),
        ]
    h = gs['hist']
    rows += [
        ('Gaussians (opacity > %.2g)' % m['min_opacity'], f"{gs['count']:,} ({gs['count_opaque']:,})"),
        ('% seen in < 3 views (all / opaque)',
         f"{_f(gs['pct_seen_lt3_views'], 1)} / {_f(gs['pct_seen_lt3_views_opaque'], 1)}"),
        ('% seen in no view', _f(gs['pct_unseen'], 1)),
        ('median max scale (m)', _f(h['max_scale_m'].get('median'), 4)),
        ('median / p95 anisotropy (max/mid)',
         f"{_f(h['anisotropy_max_mid'].get('median'), 2)} / {_f(h['anisotropy_max_mid'].get('p95'), 2)}"),
    ]
    if h.get('flatness_min_max'):
        rows.append(('median flatness (min/max)', _f(h['flatness_min_max'].get('median'), 4)))
    lines = [f"# Map evaluation: {m['run_id']}", '', f"splat: `{m['splat']}`  ",
             f"held-out views: {m['num_test_views']} (every {m['holdout_every']}th keyframe), "
             f"training views: {m['num_train_views']}", '', '| metric | value |', '|---|---|']
    lines += [f'| {k} | {v} |' for k, v in rows]
    return '\n'.join(lines) + '\n'


# ── main ────────────────────────────────────────────────────────────────────────

def eval_map(cfg: Config, run_dir: Path, splat_path: Path, out_dir: Path,
             lidar_path: Optional[Path] = None, holdout_every: Optional[int] = None,
             device: Optional[str] = None, lpips: bool = True, min_opacity: float = 0.5,
             figures: bool = True, topdown_max_z: Optional[float] = None,
             render_fn=None) -> dict:
    import torch

    from gs_explore.core.lidar import read_cloud
    from gs_explore.core.metrics import geometry_metrics
    from gs_explore.core.runpkg import RunPackage
    from gs_explore.core.trainer import views_from_package
    from gs_explore.core.visibility import view_stats
    from gs_explore.offline.train_splat import evaluate_heldout, summarize

    device = device or cfg.devices.train
    out = Path(out_dir)
    (out / 'figures').mkdir(parents=True, exist_ok=True)
    run = RunPackage(run_dir)
    splat, splat_dir = load_splat(Path(splat_path), cfg, device, render_fn)
    holdout = resolve_holdout(splat_dir, holdout_every)
    train_idx, test_idx = split_keyframes(cfg, run, holdout)
    if not test_idx:
        raise ValueError(f'no held-out keyframes with --holdout-every {holdout}')
    lidar = read_cloud(Path(lidar_path) if lidar_path else run.root / 'map.ply')
    log.info('%s: %d train / %d held-out keyframes, %d Gaussians, %d LiDAR points', run.run_id,
             len(train_idx), len(test_idx), splat.params['means'].shape[0], len(lidar))

    # 1. photometric (as `train` scores them) + LPIPS
    test_views = views_from_package(run, test_idx, cfg, device)
    lp = None
    if lpips:
        from gs_explore.core.metrics import Lpips
        lp = Lpips(cfg.eval.lpips_net if cfg.eval else 'alex', device)
    ev = cfg.eval
    refine_iters = ev.pose_refine_iters if ev is not None else 0
    rows = evaluate_heldout(splat, test_idx, test_views, out / 'renders', refine_iters,
                            ev.pose_refine_lr if ev is not None else 1e-3, lpips=lp)
    lp_vals = [r['lpips'] for r in rows if 'lpips' in r]
    photometric = {**summarize(rows, refine_iters),
                   'lpips_mean': float(np.mean(lp_vals)) if lp_vals else None, 'per_view': rows}

    # 2. depth vs LiDAR
    depth = heldout_depth(splat, test_views, lidar, cfg)

    # 3. geometry
    with torch.no_grad():
        means = splat.params['means'].detach().cpu().numpy()
        op = torch.sigmoid(splat.params['opacities']).cpu().numpy()
    opaque = means[op > min_opacity]
    geometry = geometry_metrics(opaque, lidar)
    vis_ref = visible_reference(lidar, run, train_idx + test_idx, cfg)
    geometry_visible = geometry_metrics(opaque, vis_ref)

    # 4. Gaussian statistics (view counts over the training views)
    intr = run.intrinsics.scaled(cfg.camera.image_downscale)
    K = intr.K()
    T_train = train_poses(splat_dir, run, train_idx)
    vm = torch.as_tensor(np.stack([np.linalg.inv(T) for T in T_train]), dtype=torch.float32, device=device)
    Ks = torch.as_tensor(K, dtype=torch.float32, device=device)[None].repeat(len(T_train), 1, 1)
    vs = view_stats(splat.render_fn, splat.params, vm, Ks, intr.width, intr.height,
                    cfg.prune.visibility_min_weight, cfg.prune.visibility_batch)
    counts = vs.views.cpu().numpy()
    radius = vs.max_radius_px.cpu().numpy() if vs.max_radius_px is not None else None
    gstats, arrays = gaussian_stats(splat, counts, radius, min_opacity)

    metrics = {
        'run_id': run.run_id, 'splat': str(splat_path), 'config_sha256': cfg.sha256,
        'model': {'type': splat.spec.type, 'rasterize_mode': splat.spec.rasterize_mode},
        'holdout_every': holdout, 'num_train_views': len(train_idx), 'num_test_views': len(rows),
        'min_opacity': min_opacity, 'visibility_min_weight': cfg.prune.visibility_min_weight,
        'lidar': str(lidar_path or run.root / 'map.ply'), 'lidar_points': int(len(lidar)),
        'lidar_points_visible': int(len(vis_ref)),
        'photometric': photometric, 'depth': depth, 'geometry': geometry,
        'geometry_visible': geometry_visible, 'gaussians': gstats,
    }
    (out / 'metrics.json').write_text(json.dumps(metrics, indent=2))
    (out / 'metrics.md').write_text(markdown(metrics))

    # 5. figures
    if figures:
        fig = out / 'figures'
        fig_overlays(opaque, lidar, fig)
        fig_view_count(means[op > 0.1], counts[op > 0.1], fig)
        fig_histograms(arrays, fig)
        fig_topdown_render(splat, T_train, [run.frames[i].T_world_cam for i in test_idx], K,
                           (intr.width, intr.height), fig, topdown_max_z, min_opacity)
    (out / 'DONE').write_text('')
    return metrics


def add_arguments(p: argparse.ArgumentParser) -> None:
    p.add_argument('--config', required=True, help='the config the splat was trained with')
    p.add_argument('--run', required=True, help='run package it was trained on')
    p.add_argument('--splat', required=True,
                   help='`train` output directory, its point_cloud.ply, or checkpoint.pt')
    p.add_argument('--out', required=True)
    p.add_argument('--lidar', default=None, help='GLIM cloud .ply/.pcd (default: <run>/map.ply)')
    p.add_argument('--holdout-every', type=int, default=None,
                   help="default: the splat's metrics.json, else 8")
    p.add_argument('--device', default=None)
    p.add_argument('--no-lpips', action='store_true', help='skip LPIPS (no lpips package)')
    p.add_argument('--min-opacity', type=float, default=0.5, help='Gaussians used for geometry')
    p.add_argument('--topdown-max-z', type=float, default=None,
                   help='ceiling cut for topdown_render.png (default: mean camera z + 1.5 m)')
    p.add_argument('--no-figures', action='store_true')


def run_from_args(a) -> dict:
    from gs_explore.core.config import load_config

    cfg = load_config(a.config)
    return eval_map(cfg, Path(a.run), Path(a.splat), Path(a.out),
                    Path(a.lidar) if a.lidar else None, a.holdout_every, a.device,
                    lpips=not a.no_lpips, min_opacity=a.min_opacity,
                    figures=not a.no_figures, topdown_max_z=a.topdown_max_z)


def main(argv=None) -> int:
    from gs_explore.cli import main as cli_main

    return cli_main(['eval-map', *(sys.argv[1:] if argv is None else argv)])


if __name__ == '__main__':
    raise SystemExit(main())
