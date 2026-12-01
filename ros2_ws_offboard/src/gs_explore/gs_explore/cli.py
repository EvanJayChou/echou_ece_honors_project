"""`gs-explore` / `python -m gs_explore` command line.

  export   sensor bag + GLIM dump -> run package            (any machine; no ROS needed)
  align    ICP a run's map to the held-out session's map    (any machine)
  retrain  fixed-budget training + evaluation of one run    (GPU; the NRP Job command)
  train    build a splat from one run, resumable           (GPU; e.g. on the Jetson)
  selftest synthetic scene through gsplat + the trainer     (GPU; "does this device work?")
  replay   run the online planner open-loop over a run       (GPU)

Exit codes: 0 success (or already DONE), 1 error, 2 invalid config or arguments,
3 training wall-clock limit hit (the run is invalid; never a silently shorter run).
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
    from gs_explore.core.trainer import TrainingTimeout
    from gs_explore.offline.retrain import retrain

    try:
        out = retrain(cfg, Path(a.run), Path(a.heldout), Path(a.out), seed)
    except TrainingTimeout as exc:
        logging.error('%s', exc)
        return EXIT_TIMEOUT
    print(out)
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


def _cmd_replay(a) -> int:
    cfg = load_config(a.config, expect_mode='online')    # validate before importing torch
    from gs_explore.core.determinism import seed_everything
    from gs_explore.core.runpkg import RunPackage
    from gs_explore.online.session import PlanningSession
    from gs_explore.online.transport import ReplayTransport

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
              f'reliable {d.done_fraction_smoothed:.2f}  gaussians {d.num_gaussians}')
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

    r = sub.add_parser('retrain', help='fixed-budget retrain + evaluation (NRP Job)')
    r.add_argument('--config', required=True, help='offline.yaml')
    r.add_argument('--run', required=True)
    r.add_argument('--heldout', required=True)
    r.add_argument('--out', required=True, help='results/<run_id>; writes seed_<s>/')
    g = r.add_mutually_exclusive_group(required=True)
    g.add_argument('--seed', type=int)
    g.add_argument('--seed-from-env', metavar='VAR', help='e.g. JOB_COMPLETION_INDEX')
    r.set_defaults(func=_cmd_retrain)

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
    rp.add_argument('--config', required=True, help='online.yaml')
    rp.add_argument('--run', required=True)
    rp.add_argument('--out', required=True)
    rp.set_defaults(func=_cmd_replay)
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
