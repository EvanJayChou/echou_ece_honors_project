"""Fixed-budget retrain + evaluation of one run (design §6.1 `retrain`, §7.3).

This is the NRP Job entry point. It never waits or sleeps: load, train exactly
train.iters iterations, evaluate, write results, exit. Results go to
<out>/seed_<s>.tmp and are renamed to <out>/seed_<s> with a DONE marker last; an
existing DONE makes the call a no-op, so re-submitting a Job is safe.
"""

from __future__ import annotations

import csv
import json
import logging
import platform
import shutil
import time
from pathlib import Path
from typing import Dict, List

import numpy as np
import torch
import yaml

from gs_explore import __version__
from gs_explore.core.config import Config
from gs_explore.core.determinism import seed_everything
from gs_explore.core.gaussians import save_ply
from gs_explore.core.geometry import backproject_depth, invert_pose, path_length, read_tum
from gs_explore.core.keyframes import (KeyframeSelector, evenly_subsample, laplacian_variance,
                                       select_keyframes)
from gs_explore.core.metrics import (Lpips, ObservedCoverage, auc, crop_to_bounds,
                                     fit_affine_color, psnr, reconstruction_completeness, ssim)
from gs_explore.core.render import RenderFn, write_model_spec
from gs_explore.core.runpkg import RunPackage
from gs_explore.core.trainer import (Trainer, TrainView, attach_lidar_map, prune_summary,
                                     views_from_package)

log = logging.getLogger(__name__)
LOG_EVERY = 500


_views = views_from_package


def _sharpness(pkg: RunPackage, needed: bool):
    return [laplacian_variance(pkg.load_rgb(i)) for i in range(len(pkg.frames))] if needed else None


def _so3_exp(w: torch.Tensor) -> torch.Tensor:
    th = w.norm().clamp_min(1e-12)
    k = w / th
    z = torch.zeros((), device=w.device)
    Kx = torch.stack([torch.stack([z, -k[2], k[1]]), torch.stack([k[2], z, -k[0]]),
                      torch.stack([-k[1], k[0], z])])
    return torch.eye(3, device=w.device) + torch.sin(th) * Kx + (1 - torch.cos(th)) * Kx @ Kx


def refine_pose(trainer: Trainer, v: TrainView, iters: int, lr: float) -> torch.Tensor:
    """Test-time pose refinement with the Gaussians frozen (same for every arm). `trainer`
    is anything with .params and .render(viewmats, Ks, w, h, params=...) like a Trainer."""
    delta = torch.zeros(6, device=v.K.device, requires_grad=True)
    opt = torch.optim.Adam([delta], lr=lr)
    params = {k: p.detach() for k, p in trainer.params.items()}
    gt = v.rgb.float() / 255.0
    T0 = v.T_world_cam

    def pose() -> torch.Tensor:
        dT = torch.eye(4, device=T0.device)
        dT = torch.cat([torch.cat([_so3_exp(delta[:3]), delta[3:, None]], 1), dT[3:]], 0)
        return T0 @ dT

    for _ in range(iters):
        out, _, _ = trainer.render(torch.linalg.inv(pose())[None], v.K[None], v.width, v.height,
                                   params=params)
        loss = (out[0, ..., :3] - gt).abs().mean()
        opt.zero_grad()
        loss.backward()
        opt.step()
    return pose().detach()


def _env(device) -> Dict:
    info = {'gs_explore': __version__, 'python': platform.python_version(),
            'torch': torch.__version__, 'cuda': torch.version.cuda,
            'host': platform.node()}
    try:
        import gsplat
        info['gsplat'] = gsplat.__version__
    except Exception:  # noqa: BLE001 - informational only
        info['gsplat'] = None
    if torch.device(device).type == 'cuda' and torch.cuda.is_available():
        info['gpu'] = torch.cuda.get_device_name(torch.device(device))
    return info


def retrain(cfg: Config, run_dir: Path, heldout_dir: Path, out_dir: Path, seed: int,
            render_fn: RenderFn = None) -> Path:
    final = Path(out_dir) / f'seed_{seed}'
    if (final / 'DONE').is_file():
        log.info('%s already DONE; nothing to do', final)
        return final
    tmp = final.with_name(final.name + '.tmp')
    if tmp.exists():
        shutil.rmtree(tmp)
    tmp.mkdir(parents=True)
    t_start = time.monotonic()

    gen = seed_everything(seed, cfg.train.deterministic)
    device = cfg.devices.train
    run, held = RunPackage(run_dir), RunPackage(heldout_dir)
    alignment = run.load_alignment()
    if alignment['reference_run_id'] != held.run_id:
        raise ValueError(f'{run.run_id} is aligned to {alignment["reference_run_id"]}, '
                         f'not {held.run_id}')
    T_ref_run = alignment['T_ref_run']
    T_run_ref = invert_pose(T_ref_run)

    # ── train ──
    kf_sel = KeyframeSelector.from_cfg(cfg.keyframes)
    kf_idx = select_keyframes(run.poses(), kf_sel, _sharpness(run, kf_sel.needs_sharpness))
    log.info('%s: %d keyframes of %d frames', run.run_id, len(kf_idx), len(run.frames))
    trainer = Trainer(cfg, device, render_fn, total_iters=cfg.train.iters, generator=gen)
    trainer.add_views(_views(run, kf_idx, cfg, device))
    attach_lidar_map(trainer, run)
    train_log = []
    budget = cfg.train.wall_clock_limit_s
    t_train = time.monotonic()
    while trainer.step_count < cfg.train.iters:
        n = min(LOG_EVERY, cfg.train.iters - trainer.step_count)
        remaining = budget - (time.monotonic() - t_train)
        st = trainer.step(n, time_limit_s=max(remaining, 0.0), raise_on_timeout=True)
        train_log.append({'step': trainer.step_count, 'loss': st.loss_mean,
                          'num_gaussians': st.num_gaussians,
                          'elapsed_s': round(time.monotonic() - t_train, 2),
                          **{f'loss_{k}': v for k, v in st.loss_terms.items()}})
        log.info('step %d/%d loss %.4f gaussians %d', trainer.step_count, cfg.train.iters,
                 st.loss_mean, st.num_gaussians)
    train_seconds = time.monotonic() - t_train
    save_ply(trainer.params, tmp / 'point_cloud.ply')
    write_model_spec(trainer.spec, tmp / 'point_cloud.ply', cfg.model.sh_degree)

    # ── held-out views ──
    ev = cfg.eval
    h_sel = KeyframeSelector(ev.heldout.min_translation_m, ev.heldout.min_rotation_rad,
                             ev.heldout.min_laplacian_var)
    h_idx = evenly_subsample(
        select_keyframes(held.poses(), h_sel, _sharpness(held, h_sel.needs_sharpness)),
        ev.heldout.max_views)
    lp = Lpips(ev.lpips_net, device) if 'lpips' in ev.metrics else None
    # train.appearance: also score each view after fitting the same colour transform to it
    color_corrected = cfg.train.appearance != 'none'
    rows = []
    for i, v in zip(h_idx, _views(held, h_idx, cfg, device, T_fix=T_run_ref)):
        T = refine_pose(trainer, v, ev.pose_refine_iters, ev.pose_refine_lr) \
            if ev.pose_refine_iters > 0 else v.T_world_cam
        with torch.no_grad():
            out, _, _ = trainer.render(torch.linalg.inv(T)[None], v.K[None], v.width, v.height)
        img, gt = out[0, ..., :3].clamp(0, 1), v.rgb.float() / 255.0
        row = {'heldout_idx': i, 'stamp_ns': v.stamp_ns,
               'pose_delta_m': float((T[:3, 3] - v.T_world_cam[:3, 3]).norm())}
        if 'psnr' in ev.metrics:
            row['psnr'] = psnr(img, gt)
        if 'ssim' in ev.metrics:
            row['ssim'] = float(ssim(img, gt))
        if lp is not None:
            row['lpips'] = lp(img, gt)
        if color_corrected:
            cc = fit_affine_color(img, gt)
            if 'psnr' in ev.metrics:
                row['psnr_cc'] = psnr(cc, gt)
            if 'ssim' in ev.metrics:
                row['ssim_cc'] = float(ssim(cc, gt))
            if lp is not None:
                row['lpips_cc'] = lp(cc, gt)
        rows.append(row)
        if ev.save_renders:
            from gs_explore.core.runpkg import _cv2
            (tmp / 'renders').mkdir(exist_ok=True)
            _cv2().imwrite(str(tmp / 'renders' / f'{i:06d}.png'),
                           (img.cpu().numpy()[:, :, ::-1] * 255).round().astype(np.uint8))

    # ── coverage (in the held-out frame) ──
    cov = ev.coverage
    ref_pts = crop_to_bounds(held.map_points(), cov.room_bounds)
    observed = ObservedCoverage(ref_pts, cov.voxel_m)
    t0 = int(run.manifest['exploration_start_ns'])
    horizon = (int(run.manifest['exploration_end_ns']) - t0) / 1e9
    curve = []
    K = run.intrinsics.K()
    for i, f in enumerate(run.frames):
        p, _, _, _ = backproject_depth(run.load_depth_m(i), K, T_ref_run @ f.T_world_cam,
                                       cov.depth_stride, cfg.camera.depth_min_m,
                                       cfg.camera.depth_max_m)
        curve.append(((f.stamp_ns - t0) / 1e9, observed.add(p)))
    means = trainer.params['means'].detach().cpu().numpy() @ T_ref_run[:3, :3].T + T_ref_run[:3, 3]
    opac = torch.sigmoid(trainer.params['opacities']).detach().cpu().numpy()
    completeness = reconstruction_completeness(ref_pts, means, opac, cov.voxel_m,
                                               cov.surface_dist_m, cov.min_opacity)
    _, traj_t, _ = read_tum(run.root / 'trajectory.txt')

    # ── write ──
    def agg(k):
        vals = [r[k] for r in rows if k in r and np.isfinite(r[k])]
        return {'mean': float(np.mean(vals)), 'std': float(np.std(vals)), 'n': len(vals)} if vals else None

    metrics = {
        'run_id': run.run_id, 'arm': run.manifest.get('arm'), 'heldout_id': held.run_id,
        'seed': seed, 'config_sha256': cfg.sha256,
        **{k: agg(k) for k in ('psnr', 'ssim', 'lpips') if k in ev.metrics},
        **({f'{k}_cc': agg(f'{k}_cc') for k in ('psnr', 'ssim', 'lpips') if k in ev.metrics}
           if color_corrected else {}),
        **({'model': {'type': trainer.spec.type, 'rasterize_mode': trainer.spec.rasterize_mode},
            'pose_opt': cfg.train.pose_opt, 'appearance': cfg.train.appearance,
            **trainer.correction_stats()}
           if not trainer.spec.is_default or cfg.train.pose_opt or color_corrected else {}),
        'observed_coverage_final': curve[-1][1] if curve else 0.0,
        'observed_coverage_auc': auc([c[0] for c in curve], [c[1] for c in curve], horizon),
        'reconstruction_completeness': completeness,
        'path_length_m': path_length(traj_t),
        'exploration_time_s': horizon,
        'num_keyframes': len(kf_idx), 'num_heldout_views': len(rows),
        'num_gaussians': trainer.num_gaussians, 'iters': trainer.step_count,
        'train_time_s': round(train_seconds, 1),
        'total_time_s': round(time.monotonic() - t_start, 1),
        'alignment': {k: v for k, v in alignment.items() if k != 'T_ref_run'},
    }
    if trainer.prune_log:
        metrics['prune'] = prune_summary(trainer.prune_log)
        (tmp / 'prune_log.jsonl').write_text(''.join(json.dumps(e) + '\n' for e in trainer.prune_log))
    (tmp / 'metrics.json').write_text(json.dumps(metrics, indent=2))
    _write_csv(tmp / 'per_view.csv', rows)
    _write_csv(tmp / 'train_log.csv', train_log)
    _write_csv(tmp / 'coverage_curve.csv', [{'t_s': t, 'observed_coverage': c} for t, c in curve])
    (tmp / 'config.resolved.yaml').write_text(yaml.safe_dump(cfg.to_dict(), sort_keys=False))
    (tmp / 'config_sha256.txt').write_text(cfg.sha256 + '\n')
    (tmp / 'env.json').write_text(json.dumps(_env(device), indent=2))
    (tmp / 'DONE').write_text('')
    if final.exists():
        shutil.rmtree(final)
    tmp.rename(final)
    return final


def _write_csv(path: Path, rows: List[Dict]) -> None:
    if not rows:
        path.write_text('')
        return
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
