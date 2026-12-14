"""Build a Gaussian splat from one run package (`gs-explore train`).

For looking at a map, not for the benchmark: no held-out session, no alignment, no
coverage. Every `holdout_every`-th keyframe is kept out of training and rendered at its
GLIM pose as a quality check (PSNR/SSIM, side-by-side images). Benchmark numbers come
only from `retrain` with offline.yaml on NRP (design §7.3).

Held-out metrics (metrics.json), each the mean over the held-out keyframes:
  psnr_mean / ssim_mean            at the GLIM pose, raw colours (as before)
  psnr_cc_mean / ssim_cc_mean      after fitting a 3x3 + bias colour transform to each
                                   held-out image (metrics.fit_affine_color): the camera's
                                   auto-exposure / white balance is not the model's to predict
  psnr_pr_* / psnr_pr_cc_*         after test-time pose refinement (retrain.refine_pose,
                                   Gaussians frozen; eval.pose_refine_iters > 0), raw and
                                   colour-corrected
`headline` names the one to compare (pose-refined + colour-corrected when refinement is
on, else colour-corrected); every option-free splat gets the same treatment, so arms with
and without train.pose_opt / train.appearance are scored alike.

Long runs are resumable: a checkpoint is written every `checkpoint_every` iterations,
and re-running the same command continues from it. Hitting the config's wall-clock limit
exits with code 3 after the last checkpoint, so it can be continued later.
"""

from __future__ import annotations

import csv
import json
import logging
import math
import os
import time
from pathlib import Path
from typing import List, Optional

import numpy as np
import torch
import yaml

from gs_explore.core.config import Config
from gs_explore.core.determinism import seed_everything
from gs_explore.core.gaussians import save_ply
from gs_explore.online.live import write_cameras
from gs_explore.core.keyframes import (KeyframeSelector, laplacian_variance, select_keyframes,
                                       split_holdout)
from gs_explore.core.metrics import fit_affine_color, psnr, ssim
from gs_explore.core.render import RenderFn, write_model_spec
from gs_explore.core.runpkg import RunPackage, _cv2
from gs_explore.core.trainer import (Trainer, attach_lidar_map, prune_summary,
                                     views_from_package)

log = logging.getLogger(__name__)


def train_splat(cfg: Config, run_dir: Path, out_dir: Path, seed: int = 0,
                holdout_every: int = 8, checkpoint_every: int = 1000,
                iters: Optional[int] = None, render_fn: RenderFn = None) -> Path:
    out = Path(out_dir)
    if (out / 'DONE').is_file():
        log.info('%s is already DONE (delete it to retrain)', out)
        return out
    out.mkdir(parents=True, exist_ok=True)
    total = int(iters or cfg.train.iters)
    gen = seed_everything(seed, cfg.train.deterministic)
    device = cfg.devices.train
    run = RunPackage(run_dir)

    sel = KeyframeSelector.from_cfg(cfg.keyframes)
    sharp = ([laplacian_variance(run.load_rgb(i)) for i in range(len(run.frames))]
             if sel.needs_sharpness else None)
    keyframes = select_keyframes(run.poses(), sel, sharp)
    train_idx, test_idx = split_holdout(keyframes, holdout_every)
    if not train_idx:
        raise ValueError(f'{run.run_id}: no training keyframes')
    log.info('%s: %d frames -> %d keyframes (%d train, %d test)', run.run_id, len(run.frames),
             len(keyframes), len(train_idx), len(test_idx))

    trainer = Trainer(cfg, device, render_fn, total_iters=total, generator=gen)
    trainer.add_views(views_from_package(run, train_idx, cfg, device))
    attach_lidar_map(trainer, run)
    ckpt = out / 'checkpoint.pt'
    if ckpt.is_file():
        trainer.load_checkpoint(ckpt)
        log.info('resumed from %s at step %d', ckpt, trainer.step_count)

    log_path = out / 'train_log.csv'
    new_log = not log_path.is_file()
    t0 = time.monotonic()
    with open(log_path, 'a', newline='') as fh:
        w = csv.writer(fh)
        if new_log:
            w.writerow(['step', 'loss', 'num_gaussians', 'chunk_s', 'iters_per_s'])
        while trainer.step_count < total:
            n = min(checkpoint_every, total - trainer.step_count)
            remaining = cfg.train.wall_clock_limit_s - (time.monotonic() - t0)
            st = trainer.step(n, time_limit_s=max(remaining, 0.0), raise_on_timeout=True)
            w.writerow([trainer.step_count, f'{st.loss_mean:.6f}', st.num_gaussians,
                        f'{st.seconds:.1f}', f'{st.iters / max(st.seconds, 1e-9):.2f}'])
            fh.flush()
            with open(out / 'loss_terms.jsonl', 'a') as tf:      # each loss term's mean
                tf.write(json.dumps({'step': trainer.step_count, **st.loss_terms}) + '\n')
            tmp = ckpt.with_suffix('.pt.tmp')
            trainer.save_checkpoint(tmp)
            os.replace(tmp, ckpt)
            log.info('step %d/%d  loss %.4f  gaussians %d  %.1f it/s  [%s]', trainer.step_count,
                     total, st.loss_mean, st.num_gaussians, st.iters / max(st.seconds, 1e-9),
                     ' '.join(f'{k} {v:.4g}' for k, v in st.loss_terms.items()))

    save_ply(trainer.params, out / 'point_cloud.ply')
    write_model_spec(trainer.spec, out / 'point_cloud.ply', cfg.model.sh_degree)
    write_cameras(trainer.views, out / 'cameras.json', trainer.train_poses())
    ev = cfg.eval
    refine_iters = ev.pose_refine_iters if ev is not None else 0
    test_views = views_from_package(run, test_idx, cfg, device)
    rows = evaluate_heldout(trainer, test_idx, test_views, out / 'renders', refine_iters,
                            ev.pose_refine_lr if ev is not None else 1e-3)
    metrics = {
        'run_id': run.run_id, 'seed': seed, 'config_sha256': cfg.sha256,
        'model': {'type': trainer.spec.type, 'rasterize_mode': trainer.spec.rasterize_mode},
        'pose_opt': cfg.train.pose_opt, 'appearance': cfg.train.appearance,
        'iters': trainer.step_count, 'num_gaussians': trainer.num_gaussians,
        'holdout_every': holdout_every,
        'map_options': {'flatten': cfg.flatten.enabled, 'prune': cfg.prune.enabled,
                        'depth_sup': cfg.depth_sup.enabled},
        'num_train_keyframes': len(train_idx), 'num_test_views': len(rows),
        **summarize(rows, refine_iters),
        'train_time_s': round(_logged_train_seconds(log_path), 1),
        'peak_gpu_mem_mb': (round(torch.cuda.max_memory_allocated(torch.device(device)) / 2 ** 20)
                            if torch.device(device).type == 'cuda' else None),
        **trainer.correction_stats(),
        'per_view': rows,
        'note': 'holdout from the same run, GLIM poses: a sanity check, not a benchmark metric. '
                'peak_gpu_mem_mb is the PyTorch allocator in the last invocation only',
    }
    if trainer.capped:
        metrics['capped_gaussians'] = trainer.capped
    if trainer.prune_log:
        metrics['prune'] = prune_summary(trainer.prune_log)
        (out / 'prune_log.jsonl').write_text(''.join(json.dumps(e) + '\n' for e in trainer.prune_log))
    (out / 'metrics.json').write_text(json.dumps(metrics, indent=2))
    (out / 'config.resolved.yaml').write_text(yaml.safe_dump(cfg.to_dict(), sort_keys=False))
    (out / 'DONE').write_text('')
    return out


def _logged_train_seconds(log_path: Path) -> float:
    """Training seconds over all invocations (train_log.csv chunk_s), resumes included."""
    with open(log_path, newline='') as fh:
        return float(sum(float(r['chunk_s']) for r in csv.DictReader(fh)))


METRIC_VARIANTS = ('', '_cc', '_pr', '_pr_cc')


def evaluate_heldout(renderer, idx: List[int], views, render_dir: Path, refine_iters: int = 0,
                     refine_lr: float = 1e-3, lpips=None) -> List[dict]:
    """PSNR / SSIM of each held-out view: raw and colour-corrected, and with
    refine_iters > 0 also after test-time pose refinement (and LPIPS of the raw render if
    `lpips` is given). `renderer` has .render() and .params like a Trainer. Writes ground
    truth | render [| refined + corrected] images."""
    from gs_explore.offline.retrain import refine_pose

    rows = []
    if not idx:
        return rows
    render_dir.mkdir(parents=True, exist_ok=True)
    cv2 = _cv2()
    for i, v in zip(idx, views):
        gt = v.rgb.float() / 255.0
        with torch.no_grad():
            out, _, _ = renderer.render(v.viewmat[None], v.K[None], v.width, v.height)
        img = out[0, ..., :3].clamp(0, 1)
        row = {'frame_idx': i}
        panels = [gt, img]

        def score(suffix, im):
            cc = fit_affine_color(im, gt)
            row['psnr' + suffix], row['ssim' + suffix] = psnr(im, gt), float(ssim(im, gt))
            row['psnr' + suffix + '_cc'] = psnr(cc, gt)
            row['ssim' + suffix + '_cc'] = float(ssim(cc, gt))
            return cc

        score('', img)
        if lpips is not None:
            row['lpips'] = lpips(img, gt)
        if refine_iters > 0:
            T = refine_pose(renderer, v, refine_iters, refine_lr)
            with torch.no_grad():
                out, _, _ = renderer.render(torch.linalg.inv(T)[None], v.K[None], v.width, v.height)
            panels.append(score('_pr', out[0, ..., :3].clamp(0, 1)))
            d = torch.linalg.inv(v.T_world_cam) @ T
            row['pose_delta_mm'] = float(d[:3, 3].norm()) * 1000
            row['pose_delta_deg'] = math.degrees(math.acos(
                max(-1.0, min(1.0, (float(torch.trace(d[:3, :3])) - 1) / 2))))
        pair = torch.cat(panels, dim=1).cpu().numpy()      # truth | render [| refined + cc]
        cv2.imwrite(str(render_dir / f'{i:06d}.png'),
                    (pair[:, :, ::-1] * 255).round().astype(np.uint8))
        rows.append(row)
    return rows


def summarize(rows: List[dict], refine_iters: int) -> dict:
    """Means of every metric variant present, and which one is the headline."""
    out = {}
    for suffix in METRIC_VARIANTS:
        for m in ('psnr', 'ssim'):
            vals = [r[m + suffix] for r in rows if m + suffix in r and np.isfinite(r[m + suffix])]
            if vals or suffix in ('', '_cc'):
                out[f'{m}{suffix}_mean'] = float(np.mean(vals)) if vals else None
    out['pose_refine_iters'] = refine_iters
    out['headline'] = 'psnr_pr_cc_mean' if refine_iters > 0 else 'psnr_cc_mean'
    return out
