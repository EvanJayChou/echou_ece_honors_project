"""Build a Gaussian splat from one run package (`gs-explore train`).

For looking at a map, not for the benchmark: no held-out session, no alignment, no
coverage. Every `holdout_every`-th keyframe is kept out of training and rendered at its
GLIM pose as a quality check (PSNR/SSIM, side-by-side images). Benchmark numbers come
only from `retrain` with offline.yaml on NRP (design §7.3).

Long runs are resumable: a checkpoint is written every `checkpoint_every` iterations,
and re-running the same command continues from it. Hitting the config's wall-clock limit
exits with code 3 after the last checkpoint, so it can be continued later.
"""

from __future__ import annotations

import csv
import json
import logging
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
from gs_explore.core.keyframes import KeyframeSelector, laplacian_variance, select_keyframes
from gs_explore.core.metrics import psnr, ssim
from gs_explore.core.render import RenderFn
from gs_explore.core.runpkg import RunPackage, _cv2
from gs_explore.core.trainer import Trainer, views_from_package

log = logging.getLogger(__name__)


def split_holdout(keyframes: List[int], every: int):
    """(train, test): every `every`-th keyframe is a test view (none if every <= 1)."""
    if every <= 1:
        return list(keyframes), []
    test = keyframes[every - 1::every]
    held = set(test)
    return [k for k in keyframes if k not in held], test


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
            tmp = ckpt.with_suffix('.pt.tmp')
            trainer.save_checkpoint(tmp)
            os.replace(tmp, ckpt)
            log.info('step %d/%d  loss %.4f  gaussians %d  %.1f it/s', trainer.step_count, total,
                     st.loss_mean, st.num_gaussians, st.iters / max(st.seconds, 1e-9))

    save_ply(trainer.params, out / 'point_cloud.ply')
    write_cameras(trainer.views, out / 'cameras.json')
    rows = _evaluate(trainer, run, test_idx, cfg, device, out / 'renders')
    vals = lambda k: [r[k] for r in rows if np.isfinite(r[k])]  # noqa: E731
    metrics = {
        'run_id': run.run_id, 'seed': seed, 'config_sha256': cfg.sha256,
        'iters': trainer.step_count, 'num_gaussians': trainer.num_gaussians,
        'num_train_keyframes': len(train_idx), 'num_test_views': len(rows),
        'psnr_mean': float(np.mean(vals('psnr'))) if rows else None,
        'ssim_mean': float(np.mean(vals('ssim'))) if rows else None,
        'per_view': rows,
        'note': 'holdout from the same run, GLIM poses, no pose refinement: a sanity check, '
                'not a benchmark metric',
    }
    (out / 'metrics.json').write_text(json.dumps(metrics, indent=2))
    (out / 'config.resolved.yaml').write_text(yaml.safe_dump(cfg.to_dict(), sort_keys=False))
    (out / 'DONE').write_text('')
    return out


@torch.no_grad()
def _evaluate(trainer: Trainer, run: RunPackage, test_idx: List[int], cfg: Config, device,
              render_dir: Path) -> List[dict]:
    rows = []
    if not test_idx:
        return rows
    render_dir.mkdir(exist_ok=True)
    cv2 = _cv2()
    for i, v in zip(test_idx, views_from_package(run, test_idx, cfg, device)):
        out, _, _ = trainer.render(v.viewmat[None], v.K[None], v.width, v.height)
        img, gt = out[0, ..., :3].clamp(0, 1), v.rgb.float() / 255.0
        rows.append({'frame_idx': i, 'psnr': psnr(img, gt), 'ssim': float(ssim(img, gt))})
        pair = torch.cat([gt, img], dim=1).cpu().numpy()          # ground truth | render
        cv2.imwrite(str(render_dir / f'{i:06d}.png'),
                    (pair[:, :, ::-1] * 255).round().astype(np.uint8))
    return rows
