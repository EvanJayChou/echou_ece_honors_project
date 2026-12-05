"""How well does the view-count proxy match GauSS-MI on the real splat? (design §4.7)

Runs off-board after the batch reconstruction, on any run (any arm):

  * "Truth" is GauSS-MI computed on the high-quality splat from `retrain` (seed 0): the
    geometry is the final map, and reliability is rebuilt by replaying the run's keyframes
    in order (GaussMI.update), so at each decision time it reflects only what the rover
    had seen by then. This is what the onboard splat approximates, without its
    compute limits.
  * The proxy (core/proxy.py) replays the same keyframes.
  * Decision points: the onboard planner's recorded decisions (decisions.jsonl, with the
    exact candidate sets it scored) if the run has them; otherwise every `every_s` seconds
    with candidates generated the same way the planner does.

At each decision point both score the same candidate views at the same resolution, and
we report rank agreement (Spearman rho, Kendall tau), whether they pick the same best
view, top-k overlap, and the regret of following the proxy (share of the best GauSS-MI
information lost by taking the proxy's pick). Per element: Spearman between each
Gaussian's GauSS-MI uncertainty (mean -log P) and the proxy's uncertainty at its voxel.

The online config (onboard*.yaml) supplies the keyframe rule, image downscale, GauSS-MI
and proxy parameters and the planner, so the evaluation sees what the robot's planner saw.

The splat's model.json decides how it is rendered: an antialiased splat is rendered
antialiased; a 2DGS splat is refused (GauSS-MI's per-Gaussian reliability is defined for
3D Gaussians, as the onboard planner uses them).
"""

from __future__ import annotations

import json
import logging
import math
import shutil
import time
from pathlib import Path
from typing import Dict, Optional

import numpy as np

from gs_explore.core.config import Config
from gs_explore.core.keyframes import KeyframeSelector, laplacian_variance, select_keyframes
from gs_explore.core.geometry import drop_depth_edges
from gs_explore.core.occupancy import OccupancyGrid, integrate_depth
from gs_explore.core.proxy import ViewCountProxy
from gs_explore.core.runpkg import RunPackage, resize_image
from gs_explore.core.viewpoints import (Candidate, base_from_camera, candidate_camera_poses,
                                        generate_candidates)

log = logging.getLogger(__name__)


def rank_agreement(a: np.ndarray, b: np.ndarray, top_k: int) -> Dict[str, float]:
    """a = reference (GauSS-MI), b = proxy, over the same candidates."""
    from scipy.stats import kendalltau, spearmanr

    a, b = np.asarray(a, float), np.asarray(b, float)
    n = len(a)
    out = {'n': n, 'spearman': math.nan, 'kendall': math.nan}
    if n >= 3 and np.ptp(a) > 0 and np.ptp(b) > 0:
        out['spearman'] = float(spearmanr(a, b).statistic)
        out['kendall'] = float(kendalltau(a, b).statistic)
    ia, ib = int(np.argmax(a)), int(np.argmax(b))
    k = min(top_k, n)
    out['top1_agree'] = float(ia == ib)
    out[f'top{top_k}_overlap'] = len(set(np.argsort(-a)[:k]) & set(np.argsort(-b)[:k])) / k if k else math.nan
    out['regret'] = float((a[ia] - a[ib]) / a[ia]) if a[ia] > 0 else math.nan
    return out


def _decision_points(run: RunPackage, every_s: float):
    """[(stamp_ns, candidates or None)]: recorded goal decisions, else a fixed period."""
    recorded = [d for d in run.decisions() if d.get('reason') == 'goal' and d.get('candidates')]
    if recorded:
        pts = []
        for d in recorded:
            t = int(d.get('newest_keyframe_stamp_ns') or d['stamp_ns'])
            pts.append((t, [Candidate(r[0], r[1], r[2], r[3]) for r in d['candidates']],
                        [r[4] for r in d['candidates']]))
        return 'recorded', sorted(pts, key=lambda p: p[0])
    stamps = run.stamps_ns()
    t0 = int(run.manifest.get('exploration_start_ns') or stamps[0])
    period = int(every_s * 1e9)
    ts = list(range(t0 + period, int(stamps[-1]) + 1, period))
    return 'periodic', [(t, None, None) for t in ts]


def proxy_eval(cfg: Config, run_dir: Path, splat_ply: Path, out_dir: Path, every_s: float = 30.0,
               top_k: int = 5, render_fn=None, device: Optional[str] = None,
               time_limit_s: Optional[float] = None) -> Path:
    import torch

    from gs_explore.core.gaussians import load_ply
    from gs_explore.core.render import model_render_fn, read_model_spec
    from gs_explore.core.trainer import make_view
    from gs_explore.core.uncertainty import GaussMI, reliability

    spec = read_model_spec(Path(splat_ply))
    if spec.type != '3dgs':
        raise ValueError(f'{splat_ply} is a {spec.type} splat (model.json): proxy-eval needs '
                         'a 3DGS splat, since GauSS-MI and the onboard planner are 3DGS')
    out_dir = Path(out_dir)
    if (out_dir / 'DONE').is_file():
        log.info('%s already DONE; nothing to do', out_dir)
        return out_dir
    tmp = out_dir.with_name(out_dir.name + '.tmp')
    if tmp.exists():
        shutil.rmtree(tmp)
    tmp.mkdir(parents=True)
    t_start = time.monotonic()

    device = device or cfg.devices.train
    render_fn = model_render_fn(spec, render_fn)
    run = RunPackage(run_dir)
    params = load_ply(Path(splat_ply), device)
    sh_degree = int(round(math.sqrt(params['shN'].shape[1] + 1))) - 1
    gaussmi = GaussMI(cfg.uncertainty, render_fn, sh_degree, cfg.train.packed)
    proxy = ViewCountProxy.from_cfg(cfg)
    p = cfg.planner
    rng = np.random.default_rng(cfg.seed)
    ds, rds = cfg.camera.image_downscale, cfg.uncertainty.render_downscale

    sel = KeyframeSelector.from_cfg(cfg.keyframes)     # the onboard rule, incl. its blur filter
    sharp = ([laplacian_variance(run.load_rgb(i)) for i in range(len(run.frames))]
             if sel.needs_sharpness else None)
    kf = select_keyframes(run.poses(), sel, sharp)
    source, points = _decision_points(run, every_s)
    log.info('%s: %d keyframes, %d %s decision points, %d Gaussians', run.run_id, len(kf),
             len(points), source, params['means'].shape[0])
    intr = run.intrinsics.scaled(ds)
    K = intr.K()
    Ks = K.copy()
    Ks[0, 0] /= rds
    Ks[1, 1] /= rds
    Ks[:2, 2] = (Ks[:2, 2] + 0.5) / rds - 0.5
    ws, hs = intr.width // rds, intr.height // rds
    Kt = torch.as_tensor(Ks, dtype=torch.float32, device=device)
    grid: Optional[OccupancyGrid] = None

    per_decision, per_candidate = [], []
    j = 0                                    # next keyframe to replay
    last_T: Optional[np.ndarray] = None
    for di, (t, cands, recorded_info) in enumerate(points):
        while j < len(kf) and run.frames[kf[j]].stamp_ns <= t:
            i = kf[j]
            T = run.frames[i].T_world_cam
            depth = resize_image(run.load_depth_m(i), ds, depth=True).astype(np.float32)
            if cfg.camera.depth_edge_rel is not None:     # as onboard (to_keyframes)
                depth = drop_depth_edges(depth, cfg.camera.depth_edge_rel)
            view = make_view(resize_image(run.load_rgb(i), ds), depth, intr, T, 1, device,
                             run.frames[i].stamp_ns)
            gaussmi.update(params, view)
            proxy.integrate(depth, K, T)
            if cands is None:
                base = base_from_camera(T, run.T_base_cam)
                if grid is None:
                    grid = OccupancyGrid(p.grid_resolution_m, p.grid_extent_m, base[:2, 3])
                integrate_depth(grid, depth, K, T, base[2, 3], tuple(p.obstacle_band_m),
                                p.depth_stride, cfg.camera.depth_min_m, cfg.camera.depth_max_m)
            last_T = T
            j += 1
            if time_limit_s is not None and time.monotonic() - t_start > time_limit_s:
                raise TimeoutError(f'proxy-eval exceeded {time_limit_s} s')
        if last_T is None:
            continue
        base = base_from_camera(last_T, run.T_base_cam)
        if cands is None:
            trav = grid.traversable(p.footprint_inflation_m)
            dist = grid.path_distances(tuple(base[:2, 3]), trav)
            cands = generate_candidates(grid, trav, dist, p, [tuple(base[:2, 3])], rng)
        if len(cands) < 2:
            continue
        poses = candidate_camera_poses(cands, float(base[2, 3]), run.T_base_cam)
        pt = torch.as_tensor(poses, dtype=torch.float32, device=device)
        gm = torch.cat([gaussmi.information(params, pt[k:k + p.score_batch], Kt, ws, hs)
                        for k in range(0, len(pt), p.score_batch)]).cpu().numpy()
        px = proxy.information(poses, Ks, ws, hs)
        row = {'decision': di, 'stamp_ns': t, 'keyframes_seen': j, **rank_agreement(gm, px, top_k)}

        with torch.no_grad():
            f = (-torch.log(reliability(params))).mean(-1).cpu().numpy()
        u = proxy.uncertainty_at(params['means'].detach().cpu().numpy())
        row['element_spearman'] = rank_agreement(f, u, 1)['spearman']
        if recorded_info is not None:
            row['recorded_vs_proxy_spearman'] = rank_agreement(np.asarray(recorded_info), px, 1)['spearman']
        per_decision.append(row)
        for ci, c in enumerate(cands):
            per_candidate.append({'decision': di, 'candidate': ci, 'x': c.x, 'y': c.y, 'yaw': c.yaw,
                                  'path_m': c.path_m, 'gaussmi_info': float(gm[ci]),
                                  'proxy_info': float(px[ci]),
                                  'recorded_info': (float(recorded_info[ci])
                                                    if recorded_info is not None else math.nan)})

    def stat(k):
        v = np.array([r[k] for r in per_decision if k in r and np.isfinite(r[k])])
        return {'mean': float(v.mean()), 'median': float(np.median(v)), 'n': int(len(v))} if len(v) else None

    keys = ['spearman', 'kendall', 'top1_agree', f'top{top_k}_overlap', 'regret', 'element_spearman',
            'recorded_vs_proxy_spearman']
    summary = {'run_id': run.run_id, 'arm': run.manifest.get('arm'), 'decision_source': source,
               'num_decisions': len(per_decision), 'num_keyframes': len(kf),
               'splat': str(splat_ply), 'num_gaussians': int(params['means'].shape[0]),
               'config_sha256': cfg.sha256, 'top_k': top_k,
               **{k: stat(k) for k in keys},
               'total_time_s': round(time.monotonic() - t_start, 1)}
    from gs_explore.offline.retrain import _write_csv
    _write_csv(tmp / 'per_decision.csv', per_decision)
    _write_csv(tmp / 'per_candidate.csv', per_candidate)
    (tmp / 'summary.json').write_text(json.dumps(summary, indent=2))
    (tmp / 'DONE').write_text('')
    if out_dir.exists():
        shutil.rmtree(out_dir)
    tmp.rename(out_dir)
    return out_dir
