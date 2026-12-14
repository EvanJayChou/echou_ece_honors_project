"""`gs-explore` / `python -m gs_explore` command line.

  export      sensor bag + GLIM dump -> run package          (any machine; no ROS needed)
  align       ICP a run's map to the held-out session's map  (any machine)
  prep        NRP stage 1: export + align from the store      (CPU Job)
  retrain     NRP stage 2: fixed-budget retrain + evaluation  (GPU Job, one pod per seed)
  proxy-eval  NRP stage 3: view-count proxy vs GauSS-MI      (GPU Job)
  push        upload a bag / GLIM dump / run package to the store (S3)
  train       build a splat from one run, resumable          (GPU; e.g. on the Jetson)
  selftest    synthetic scene through gsplat + the trainer    (GPU; "does this device work?")
  replay      run the onboard planner open-loop over a run    (GPU for gaussmi; CPU for proxy)
  view        browse a splat .ply in a web browser            (GPU renders; any browser views)
  export-ns   run package -> Nerfstudio dataset (splatfacto)  (any machine)
  eval-splat  score any 3DGS .ply on the held-out keyframes   (GPU; e.g. splatfacto's)
  eval-map    a splat as a map: photometric, depth and geometry vs the GLIM map, figures (GPU)
  map-ablation  train + eval-map per flatten / prune / depth_sup arm, one table (GPU; batch)

The live onboard planner is a ROS 2 node: python -m gs_explore.ros.explorer_node.

Exit codes: 0 success (or already DONE), 1 error, 2 invalid config or arguments,
3 wall-clock limit hit (the run is invalid; never a silently shorter run).
"""

from __future__ import annotations

import argparse
import logging
import os
import sys
from pathlib import Path

from gs_explore.core.config import ConfigError, load_config
from gs_explore.core.determinism import configure_cuda_env

EXIT_OK, EXIT_ERROR, EXIT_CONFIG, EXIT_TIMEOUT = 0, 1, 2, 3


def _cmd_export(a) -> int:
    from gs_explore.offline.export import export_run

    cfg = load_config(a.config, expect_mode='offline')
    out = export_run(cfg, Path(a.bag), Path(a.glim_dump), Path(a.runs_root), a.run_id, a.arm,
                     a.session, a.start_ns, a.end_ns)
    print(out)
    return EXIT_OK


def _cmd_align(a) -> int:
    from gs_explore.core.runpkg import RunPackage
    from gs_explore.offline.align import align_run

    cfg = load_config(a.config, expect_mode='offline')
    res = align_run(RunPackage(Path(a.run)), RunPackage(Path(a.reference)), cfg.align)
    print(f'fitness {res.fitness:.3f}  rmse {res.rmse:.4f} m  iterations {res.iterations}')
    return EXIT_OK


def _seed(a) -> int:
    if a.seed_from_env:
        val = os.environ.get(a.seed_from_env)
        if val is None or not val.isdigit():
            raise ConfigError(f'--seed-from-env: ${a.seed_from_env} is {val!r}, not an integer')
        return int(val)
    return a.seed


def _cmd_retrain(a) -> int:
    cfg = load_config(a.config, expect_mode='offline')   # validate before importing torch
    seed = _seed(a)
    if a.store is None and a.out is None:
        raise ConfigError('retrain: give --out (local paths) or --store (run ids)')
    from gs_explore.core.trainer import TrainingTimeout

    try:
        if a.store:
            from gs_explore.offline.batch import retrain_stage
            from gs_explore.offline.store import open_store
            out = retrain_stage(cfg, open_store(a.store), a.run, a.heldout, seed, Path(a.scratch))
        else:
            from gs_explore.offline.retrain import retrain
            out = retrain(cfg, Path(a.run), Path(a.heldout), Path(a.out), seed)
    except TrainingTimeout as exc:
        logging.error('%s', exc)
        return EXIT_TIMEOUT
    print(out)
    return EXIT_OK


def _cmd_prep(a) -> int:
    cfg = load_config(a.config, expect_mode='offline')
    from gs_explore.offline.batch import prep
    from gs_explore.offline.store import open_store

    print(prep(cfg, open_store(a.store), a.bag, a.run_id, a.arm, a.session, a.heldout,
               Path(a.scratch)))
    return EXIT_OK


def _cmd_proxy_eval(a) -> int:
    cfg = load_config(a.config, expect_mode='online')    # validate before importing torch
    try:
        if a.store:
            from gs_explore.offline.batch import proxy_eval_stage
            from gs_explore.offline.store import open_store
            out = proxy_eval_stage(cfg, open_store(a.store), a.run, a.seed, Path(a.scratch),
                                   a.every_s, a.top_k, time_limit_s=a.time_limit_s)
        else:
            if not (a.splat and a.out):
                raise ConfigError('proxy-eval without --store needs --splat and --out')
            from gs_explore.offline.proxy_eval import proxy_eval
            out = proxy_eval(cfg, Path(a.run), Path(a.splat), Path(a.out), a.every_s, a.top_k,
                             device=a.device, time_limit_s=a.time_limit_s)
    except TimeoutError as exc:
        logging.error('%s', exc)
        return EXIT_TIMEOUT
    print(out)
    return EXIT_OK


def _cmd_push(a) -> int:
    from gs_explore.offline.store import open_store

    src = Path(a.path)
    if not src.exists():
        raise ConfigError(f'push: {src} does not exist')
    store = open_store(a.store)
    key = a.key or f'{a.kind}/{src.name if src.is_dir() else src.stem}'
    if store.exists(key) and not a.overwrite:
        logging.info('%s/%s already exists; skipping (--overwrite to replace)', store.url, key)
        return EXIT_OK
    store.put_tree(src, key)
    print(f'{store.url}/{key}')
    return EXIT_OK


def _cmd_train(a) -> int:
    cfg = load_config(a.config, expect_mode='offline')   # validate before importing torch
    from gs_explore.core.trainer import TrainingTimeout
    from gs_explore.offline.train_splat import train_splat

    try:
        out = train_splat(cfg, Path(a.run), Path(a.out), a.seed, a.holdout_every,
                          a.checkpoint_every, a.iters)
    except TrainingTimeout as exc:
        logging.error('%s (checkpoint kept: re-run the same command to continue)', exc)
        return EXIT_TIMEOUT
    print(out)
    return EXIT_OK


def _cmd_selftest(a) -> int:
    cfg = load_config(a.config)
    from gs_explore.core.selftest import run_selftest

    res = run_selftest(cfg, a.device, a.iters, width=a.width, height=a.height)
    for k, v in res.items():
        print(f'{k:16s} {v:.3f}' if isinstance(v, float) else f'{k:16s} {v}')
    return EXIT_OK if res['passed'] else EXIT_ERROR


def _cmd_export_ns(a) -> int:
    cfg = load_config(a.config)
    from gs_explore.offline.nerfstudio import export_nerfstudio

    out = export_nerfstudio(cfg, Path(a.run), Path(a.out), a.holdout_every)
    print(f'{out}\nnext, on a CUDA machine with nerfstudio: {out}/run_splatfacto.sh')
    return EXIT_OK


def _cmd_eval_splat(a) -> int:
    cfg = load_config(a.config)
    from gs_explore.offline.nerfstudio import eval_splat

    m = eval_splat(cfg, Path(a.run), Path(a.dataset), Path(a.splat), Path(a.out),
                   Path(a.ns_transforms) if a.ns_transforms else None, a.device, lpips=a.lpips)
    print(f"psnr {m['psnr_mean']:.2f}  ssim {m['ssim_mean']:.3f}"
          + (f"  lpips {m['lpips_mean']:.3f}" if m['lpips_mean'] is not None else '')
          + f"  ({m['num_test_views']} held-out views) -> {a.out}/metrics.json")
    return EXIT_OK


def _cmd_eval_map(a) -> int:
    from gs_explore.offline.eval_map import run_from_args

    m = run_from_args(a)
    g = m['geometry_visible']
    print(f"psnr_cc {m['photometric'].get('psnr_cc_mean')}  depth abs_rel {m['depth']['abs_rel']}  "
          f"chamfer {g['chamfer_m']}  F@5cm {g['fscore_5cm']}  -> {a.out}/metrics.md")
    return EXIT_OK


def _cmd_map_ablation(a) -> int:
    from gs_explore.offline.map_ablation import run_from_args

    return run_from_args(a)


def _cmd_view(a) -> int:
    from gs_explore.viewer import serve

    serve(a.ply, a.host, a.port, a.device, a.max_res, a.watch)
    return EXIT_OK


def _cmd_replay(a) -> int:
    cfg = load_config(a.config, expect_mode='online')    # validate before importing torch
    from gs_explore.core.runpkg import RunPackage
    from gs_explore.online.session import PlanningSession
    from gs_explore.online.transport import ReplayTransport

    gen = None
    if cfg.uncertainty.method == 'gaussmi':
        from gs_explore.core.determinism import seed_everything
        gen = seed_everything(cfg.seed, cfg.train.deterministic)
    run = RunPackage(Path(a.run))
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    period = cfg.replay.cycle_period_s if cfg.replay else 30.0
    session = PlanningSession(cfg, run.T_base_cam, out_dir=out, generator=gen)
    decisions = session.run(ReplayTransport(run, period, out / 'decisions.jsonl'))
    for d in decisions:
        goal = 'none' if d.goal is None else f'({d.goal[0]:.2f}, {d.goal[1]:.2f}, {d.goal[2]:.2f})'
        print(f'cycle {d.cycle:3d}  {d.reason:13s} goal {goal}  score {d.score:.4f}  '
              f'reliable {d.done_fraction_smoothed:.2f}  elements {d.num_gaussians}')
    return EXIT_OK


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog='gs-explore', description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('-v', '--verbose', action='store_true')
    sub = p.add_subparsers(dest='command', required=True)

    e = sub.add_parser('export', help='sensor bag + GLIM dump -> run package')
    e.add_argument('--config', required=True, help='offline.yaml')
    e.add_argument('--bag', required=True, help='rosbag2 directory or .mcap')
    e.add_argument('--glim-dump', required=True, help='GLIM dump directory (traj_lidar.txt)')
    e.add_argument('--runs-root', required=True)
    e.add_argument('--run-id', required=True)
    e.add_argument('--arm', required=True, help='frontier | nbv | frontier3d | heldout | teleop')
    e.add_argument('--session', required=True, help='session id (same room/lighting block)')
    e.add_argument('--start-ns', type=int, default=None, help='override the mission start')
    e.add_argument('--end-ns', type=int, default=None, help='override the mission end')
    e.set_defaults(func=_cmd_export)

    al = sub.add_parser('align', help="ICP a run's map to the held-out session map")
    al.add_argument('--config', required=True, help='offline.yaml')
    al.add_argument('--run', required=True)
    al.add_argument('--reference', required=True, help="the session's held-out run package")
    al.set_defaults(func=_cmd_align)

    pr = sub.add_parser('prep', help='NRP stage 1: bag + GLIM dump from the store -> run package')
    pr.add_argument('--config', required=True, help='offline.yaml')
    pr.add_argument('--store', required=True, help='s3://bucket/prefix or a directory')
    pr.add_argument('--bag', required=True, help='bag name under bags/ (its GLIM dump: bags/<bag>_glim)')
    pr.add_argument('--run-id', required=True)
    pr.add_argument('--arm', required=True, help='frontier | nbv | nbv_proxy | frontier3d | heldout | teleop')
    pr.add_argument('--session', required=True)
    pr.add_argument('--heldout', default=None, help="held-out run id to align to (omit for the held-out run itself)")
    pr.add_argument('--scratch', default='/scratch')
    pr.set_defaults(func=_cmd_prep)

    r = sub.add_parser('retrain', help='fixed-budget retrain + evaluation (NRP stage 2)')
    r.add_argument('--config', required=True, help='offline.yaml')
    r.add_argument('--run', required=True, help='run package path, or run id with --store')
    r.add_argument('--heldout', required=True, help='held-out run package path, or run id with --store')
    r.add_argument('--out', default=None, help='results/<run_id>; writes seed_<s>/ (local mode)')
    r.add_argument('--store', default=None, help='s3://bucket/prefix or a directory: pull inputs, push results')
    r.add_argument('--scratch', default='/scratch')
    g = r.add_mutually_exclusive_group(required=True)
    g.add_argument('--seed', type=int)
    g.add_argument('--seed-from-env', metavar='VAR', help='e.g. JOB_COMPLETION_INDEX')
    r.set_defaults(func=_cmd_retrain)

    pe = sub.add_parser('proxy-eval', help='view-count proxy vs GauSS-MI on a finished splat (NRP stage 3)')
    pe.add_argument('--config', required=True, help='the onboard config the run used (onboard*.yaml)')
    pe.add_argument('--run', required=True, help='run package path, or run id with --store')
    pe.add_argument('--splat', default=None, help='point_cloud.ply from retrain (local mode)')
    pe.add_argument('--out', default=None, help='output directory (local mode)')
    pe.add_argument('--store', default=None, help='s3://bucket/prefix or a directory')
    pe.add_argument('--seed', type=int, default=0, help='which retrain seed\'s splat (store mode)')
    pe.add_argument('--scratch', default='/scratch')
    pe.add_argument('--every-s', type=float, default=30.0,
                    help='decision period when the run has no recorded decisions')
    pe.add_argument('--top-k', type=int, default=5)
    pe.add_argument('--device', default=None)
    pe.add_argument('--time-limit-s', type=float, default=None)
    pe.set_defaults(func=_cmd_proxy_eval)

    pu = sub.add_parser('push', help='upload a bag, GLIM dump or run package to the store')
    pu.add_argument('path', help='local directory or file')
    pu.add_argument('--store', required=True, help='s3://bucket/prefix or a directory')
    pu.add_argument('--kind', default='bags', choices=['bags', 'runs'], help='top-level folder')
    pu.add_argument('--key', default=None, help='explicit key (default: <kind>/<name>)')
    pu.add_argument('--overwrite', action='store_true')
    pu.set_defaults(func=_cmd_push)

    t = sub.add_parser('train', help='build a splat from one run package (resumable; not a benchmark)')
    t.add_argument('--config', required=True, help='offline-mode config, e.g. jetson.yaml')
    t.add_argument('--run', required=True)
    t.add_argument('--out', required=True, help='output directory (checkpoint, PLY, renders)')
    t.add_argument('--seed', type=int, default=0)
    t.add_argument('--iters', type=int, default=None, help='override train.iters')
    t.add_argument('--holdout-every', type=int, default=8,
                   help='every N-th keyframe is a test view (0 = none)')
    t.add_argument('--checkpoint-every', type=int, default=1000)
    t.set_defaults(func=_cmd_train)

    s = sub.add_parser('selftest', help='synthetic scene through gsplat + the trainer (GPU check)')
    s.add_argument('--config', required=True, help='config whose model/strategy to test')
    s.add_argument('--device', default='cuda:0')
    s.add_argument('--iters', type=int, default=500)
    s.add_argument('--width', type=int, default=160)
    s.add_argument('--height', type=int, default=120)
    s.set_defaults(func=_cmd_selftest)

    rp = sub.add_parser('replay', help='online planner, open-loop over a recorded run')
    rp.add_argument('--config', required=True, help='onboard.yaml or onboard_proxy.yaml')
    rp.add_argument('--run', required=True)
    rp.add_argument('--out', required=True)
    rp.set_defaults(func=_cmd_replay)

    en = sub.add_parser('export-ns', help='run package -> Nerfstudio dataset for splatfacto')
    en.add_argument('--config', required=True, help='the config you compare against (e.g. jetson_hq.yaml): '
                    'same keyframes, held-out split and resolution as gs-explore train')
    en.add_argument('--run', required=True)
    en.add_argument('--out', required=True, help='new (empty) dataset directory')
    en.add_argument('--holdout-every', type=int, default=8, help='as gs-explore train')
    en.set_defaults(func=_cmd_export_ns)

    es = sub.add_parser('eval-splat', help='score a 3DGS .ply on the held-out keyframes (our metrics)')
    es.add_argument('--config', required=True, help='the same config as export-ns')
    es.add_argument('--run', required=True)
    es.add_argument('--dataset', required=True, help='the export-ns directory (split.json)')
    es.add_argument('--splat', required=True, help='.ply, e.g. <dataset>/splatfacto/splat.ply')
    es.add_argument('--ns-transforms', default=None,
                    help="Nerfstudio's dataparser_transforms.json (omit for a splat already in the world frame)")
    es.add_argument('--out', required=True)
    es.add_argument('--device', default=None)
    es.add_argument('--lpips', action='store_true', help='also LPIPS (needs the lpips package)')
    es.set_defaults(func=_cmd_eval_splat)

    from gs_explore.offline import eval_map as _eval_map, map_ablation as _map_ablation
    em = sub.add_parser('eval-map', help='evaluate a splat as a map against the GLIM cloud (headless)')
    _eval_map.add_arguments(em)
    em.set_defaults(func=_cmd_eval_map)
    ma = sub.add_parser('map-ablation', help='flatten / prune / depth_sup ablation: train + eval-map per arm')
    _map_ablation.add_arguments(ma)
    ma.set_defaults(func=_cmd_map_ablation)

    v = sub.add_parser('view', help='browse a splat .ply in a web browser (rendered with gsplat here)')
    v.add_argument('ply', help='.ply, or a directory with map_final.ply / point_cloud.ply / map_latest.ply')
    v.add_argument('--port', type=int, default=8080)
    v.add_argument('--host', default='0.0.0.0', help='0.0.0.0 = reachable from other machines too')
    v.add_argument('--device', default='cuda:0')
    v.add_argument('--max-res', type=int, default=960, help='longer image side, pixels')
    v.add_argument('--watch', action='store_true', help='reload when the file changes (map_latest.ply)')
    v.set_defaults(func=_cmd_view)
    return p


def main(argv=None) -> int:
    configure_cuda_env()
    args = build_parser().parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format='%(asctime)s %(levelname)s %(name)s: %(message)s')
    try:
        return args.func(args)
    except ConfigError as exc:
        logging.error('config: %s', exc)
        return EXIT_CONFIG
    except Exception:  # noqa: BLE001 - the Job status must say "failed", with a traceback
        logging.exception('%s failed', args.command)
        return EXIT_ERROR


if __name__ == '__main__':
    sys.exit(main())
