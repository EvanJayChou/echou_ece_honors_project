"""The NRP batch stages, each one Job pod that pulls from the store, works, pushes, exits.

  1. prep        bag + GLIM dump -> run package (+ ICP alignment to the held-out run)   CPU
  2. retrain     run package -> high-quality splat + metrics, one pod per seed          GPU
  3. proxy-eval  proxy vs GauSS-MI on the seed-0 splat                                   GPU

Every stage is idempotent: if its completion marker is already in the store it exits 0
without downloading anything, so re-submitting after a failure only redoes what's missing.
Store layout: offline/store.py. Design: docs/3dgs_design.md §6.
"""

from __future__ import annotations

import logging
from pathlib import Path
from typing import Optional

from gs_explore.core.config import Config
from gs_explore.offline.store import Store, fetch

log = logging.getLogger(__name__)


def run_key(run_id: str) -> str:
    return f'runs/{run_id}'


def prep(cfg: Config, store: Store, bag: str, run_id: str, arm: str, session: str,
         heldout: Optional[str], scratch: Path) -> str:
    """Stage 1. Returns the run package's key."""
    from gs_explore.core.runpkg import RunPackage
    from gs_explore.offline.align import align_run
    from gs_explore.offline.export import export_run

    key = run_key(run_id)
    needs_align = heldout is not None and arm != 'heldout'
    done_marker = f'{key}/alignment.yaml' if needs_align else f'{key}/manifest.yaml'
    if store.exists(done_marker):
        log.info('%s/%s exists; prep already done', store.url, done_marker)
        return key
    scratch = Path(scratch)
    bag_dir = fetch(store, f'bags/{bag}', scratch / 'bags' / bag, 'bag')
    dump = fetch(store, f'bags/{bag}_glim', scratch / 'bags' / f'{bag}_glim', 'GLIM dump')
    run_dir = export_run(cfg, _bag_path(bag_dir), dump, scratch / 'runs', run_id, arm, session)
    if needs_align:
        ref = fetch(store, run_key(heldout), scratch / 'runs' / heldout, 'held-out run package')
        res = align_run(RunPackage(run_dir), RunPackage(ref), cfg.align)
        log.info('aligned to %s: fitness %.3f rmse %.4f m', heldout, res.fitness, res.rmse)
    # manifest.yaml goes up after the frames; alignment.yaml (if any) is last of all.
    align_file = Path(run_dir) / 'alignment.yaml'
    held_back = Path(run_dir).parent / f'{run_id}.alignment.yaml'
    if align_file.is_file():
        align_file.rename(held_back)
    store.put_tree(run_dir, key)
    if held_back.is_file():
        held_back.rename(align_file)
        store.put_file(align_file, f'{key}/alignment.yaml')
    return key


def _bag_path(bag_dir: Path) -> Path:
    """A rosbag2 directory, or the single .mcap inside a directory without metadata.yaml."""
    if (bag_dir / 'metadata.yaml').is_file():
        return bag_dir
    mcaps = sorted(bag_dir.glob('*.mcap'))
    return mcaps[0] if len(mcaps) == 1 else bag_dir


def retrain_stage(cfg: Config, store: Store, run_id: str, heldout: str, seed: int,
                  scratch: Path, render_fn=None) -> str:
    """Stage 2 (one seed). Returns the results key."""
    from gs_explore.offline.retrain import retrain

    key = f'results/{run_id}/seed_{seed}'
    if store.exists(f'{key}/DONE'):
        log.info('%s/%s/DONE exists; nothing to do', store.url, key)
        return key
    scratch = Path(scratch)
    run_dir = fetch(store, run_key(run_id), scratch / 'runs' / run_id, 'run package')
    held_dir = fetch(store, run_key(heldout), scratch / 'runs' / heldout, 'held-out run package')
    out = retrain(cfg, run_dir, held_dir, scratch / 'results' / run_id, seed, render_fn)
    store.put_tree(out, key)
    return key


def proxy_eval_stage(cfg: Config, store: Store, run_id: str, seed: int, scratch: Path,
                     every_s: float, top_k: int, render_fn=None,
                     time_limit_s: Optional[float] = None) -> str:
    """Stage 3. Returns the results key."""
    from gs_explore.offline.proxy_eval import proxy_eval

    key = f'results/{run_id}/proxy_eval'
    if store.exists(f'{key}/DONE'):
        log.info('%s/%s/DONE exists; nothing to do', store.url, key)
        return key
    scratch = Path(scratch)
    run_dir = fetch(store, run_key(run_id), scratch / 'runs' / run_id, 'run package')
    if not store.exists(f'results/{run_id}/seed_{seed}/DONE'):
        raise FileNotFoundError(f'no finished retrain at {store.url}/results/{run_id}/seed_{seed}: '
                                f'run stage 2 first')
    splat_dir = scratch / 'results' / run_id / f'seed_{seed}'
    fetch(store, f'results/{run_id}/seed_{seed}', splat_dir, 'retrain result')
    out = proxy_eval(cfg, run_dir, splat_dir / 'point_cloud.ply', scratch / 'proxy_eval',
                     every_s, top_k, render_fn, time_limit_s=time_limit_s)
    store.put_tree(out, key)
    return key
