"""Trainer, GauSS-MI reliability, replay session and retrain, on the CPU stand-in renderer.

These test the plumbing and the math, not image quality: real rendering (gsplat) and the
gsplat densification strategies need CUDA and are exercised on a GPU, not here.
"""

import json
import math

import numpy as np
import pytest
import torch

from conftest import (CONFIG_DIR, T_base_cam, T_base_lidar, fake_render,
                      scene_frames, small_intrinsics)
from gs_explore.core.config import load_config
from gs_explore.core.gaussians import RELI_CHANNELS, activated, to_parameters
from gs_explore.core.geometry import invert_pose, rotmat_to_quat, write_tum
from gs_explore.core.runpkg import RunPackage, RunPackageWriter, write_alignment
from gs_explore.core.trainer import Trainer, TrainingTimeout, make_view
from gs_explore.core.uncertainty import GaussMI, directional_coeffs, reliability
from gs_explore.offline.retrain import retrain
from gs_explore.online.session import PlanningSession
from gs_explore.online.transport import ReplayTransport
from rover_bag import room_points


def _offline_cfg(**train):
    cfg = load_config(CONFIG_DIR / 'offline.yaml')
    cfg.devices.train = 'cpu'
    cfg.strategy.type = 'none'
    cfg.model.sh_degree = 1
    cfg.model.init.pixel_stride = 4
    cfg.keyframes.min_laplacian_var = None
    cfg.train.iters = train.get('iters', 40)
    cfg.train.wall_clock_limit_s = train.get('limit', 600.0)
    cfg.train.sh_degree_interval = 10
    cfg.eval.metrics = ['psnr', 'ssim']
    cfg.eval.pose_refine_iters = 3
    cfg.eval.heldout.min_laplacian_var = None
    cfg.eval.heldout.min_translation_m = 0.1
    return cfg


def _views(cfg, n=8):
    intr = small_intrinsics()
    return [make_view(rgb, depth, intr, T, 1, 'cpu', i) for i, (T, rgb, depth)
            in enumerate(scene_frames(n, intr))]


def _trainer(cfg, seed=0, total=None):
    return Trainer(cfg, 'cpu', fake_render, total_iters=total,
                   generator=torch.Generator().manual_seed(seed))


# ── trainer ──
def test_loss_decreases():
    cfg = _offline_cfg()
    tr = _trainer(cfg, total=200)
    tr.add_views(_views(cfg))
    first = tr.step(15).loss_mean
    for _ in range(8):
        last = tr.step(15).loss_mean
    assert last < 0.8 * first


def test_append_keeps_optimizer_state_consistent():
    cfg = _offline_cfg()
    tr = _trainer(cfg)
    vs = _views(cfg, 8)
    tr.add_views(vs[:4])
    tr.step(5)
    n0 = tr.num_gaussians
    added = tr.add_views(vs[4:])
    assert added > 0 and tr.num_gaussians == n0 + added
    with_state = 0
    for name, opt in tr.optimizers.items():
        p = tr.params[name]
        assert opt.param_groups[0]['params'][0] is p
        st = opt.state.get(p, {})
        if st:                                   # shN has no grad (and no state) before SH>0
            with_state += 1
            assert st['exp_avg'].shape == p.shape and st['exp_avg_sq'].shape == p.shape
    assert with_state >= 5
    assert tr.params['reli'].shape == (tr.num_gaussians, RELI_CHANNELS)
    assert not tr.params['reli'].requires_grad
    tr.step(5)                                   # still trains after appending


def test_max_gaussians_cap():
    cfg = _offline_cfg()
    cfg.model.max_gaussians = 100
    tr = _trainer(cfg)
    tr.add_views(_views(cfg, 6))
    assert tr.num_gaussians == 100
    assert tr.add_views(_views(cfg, 2)) == 0


def test_same_seed_same_run():
    cfg = _offline_cfg()
    a, b = _trainer(cfg, 7), _trainer(cfg, 7)
    a.add_views(_views(cfg))
    b.add_views(_views(cfg))
    la = [a.step(5).loss_mean for _ in range(4)]
    lb = [b.step(5).loss_mean for _ in range(4)]
    assert la == lb


def test_checkpoint_roundtrip(tmp_path):
    cfg = _offline_cfg()
    a = _trainer(cfg, 3, total=100)
    a.add_views(_views(cfg))
    a.step(10)
    a.save_checkpoint(tmp_path / 'ck.pt')
    b = _trainer(cfg, 99, total=100)
    b.views = a.views
    b.load_checkpoint(tmp_path / 'ck.pt')
    assert b.step_count == 10
    for k in a.params:
        assert torch.equal(a.params[k].detach(), b.params[k].detach())
    assert a.step(5).loss_mean == b.step(5).loss_mean


def test_timeout_raises():
    cfg = _offline_cfg()
    tr = _trainer(cfg)
    tr.add_views(_views(cfg))
    with pytest.raises(TrainingTimeout):
        tr.step(1000, time_limit_s=0.0, raise_on_timeout=True)


# ── GauSS-MI ──
def _small_model(n=25, seed=0):
    g = torch.Generator().manual_seed(seed)
    means = torch.rand((n, 3), generator=g) * torch.tensor([2.0, 2.0, 1.0]) - torch.tensor([1.0, 1.0, -0.2])
    t = {'means': means, 'scales': torch.full((n, 3), math.log(0.15)),
         'quats': torch.tensor([[1.0, 0, 0, 0]]).repeat(n, 1),
         'opacities': torch.full((n,), 1.0), 'sh0': torch.rand((n, 1, 3), generator=g) - 0.5,
         'shN': torch.zeros((n, 0, 3)),
         'reli': torch.randn((n, RELI_CHANNELS), generator=g)}
    return to_parameters(t, 'cpu')


def _weights(params, view):
    """Explicit per-Gaussian blending weights (H, W, N): render one-hot colors."""
    a = activated(params)
    n = a['means'].shape[0]
    out, _, _ = fake_render(a['means'], a['quats'], a['scales'], a['opacities'], torch.eye(n),
                            view.viewmat[None], view.K[None], view.width, view.height)
    return out[0]


def test_directional_coeffs():
    c = directional_coeffs(torch.tensor([[2.0, 0, 0], [0, -3.0, 0]]), torch.zeros((1, 3)))[0]
    assert torch.allclose(c, torch.tensor([[1.0, 0, 0, 0], [0, 0, 0, 1.0]]))


def test_gaussmi_update_equals_bruteforce():
    cfg = load_config(CONFIG_DIR / 'onboard.yaml').uncertainty
    cfg.touch_min_weight = 0.0
    params = _small_model()
    intr = small_intrinsics()
    T, rgb, depth = scene_frames(1, intr)[0]
    T = T.copy()
    T[:3, 3] = [0.0, 0.0, 0.2]
    T[:3, :3] = invert_pose(np.eye(4))[:3, :3] @ T[:3, :3]
    view = make_view(rgb, depth, intr, T, 1, 'cpu')
    gm = GaussMI(cfg, fake_render, sh_degree=0)
    before = params['reli'].detach().clone()

    a = activated(params)
    out, _, _ = fake_render(a['means'], a['quats'], a['scales'], a['opacities'], a['colors'],
                            view.viewmat[None], view.K[None], view.width, view.height,
                            sh_degree=0, render_mode='RGB+ED')
    L = gm.loss_image(out[0, ..., :3], out[0, ..., 3], view.rgb.float() / 255, view.depth)
    Lp = -torch.log((cfg.lambda_L * L).clamp_min(cfg.min_loss))
    W = _weights(params, view)                                         # (H, W, N)
    s = torch.einsum('hwn,hw->n', W, Lp)
    coeff = directional_coeffs(params['means'].detach(), view.T_world_cam[None, :3, 3])[0]
    clip = cfg.logodds_clip
    expect = (before + (cfg.lambda_T * s[:, None] * coeff).clamp(-clip, clip)).clamp(-clip, clip)

    gm.update(params, view)
    assert torch.allclose(params['reli'].detach(), expect, atol=1e-4)


def test_information_equals_bruteforce():
    cfg = load_config(CONFIG_DIR / 'onboard.yaml').uncertainty
    params = _small_model(seed=1)
    intr = small_intrinsics()
    poses = [T for T, _, _ in scene_frames(3, intr)]
    views = [make_view(np.zeros((intr.height, intr.width, 3), np.uint8),
                       np.zeros((intr.height, intr.width), np.float32), intr, T, 1, 'cpu')
             for T in poses]
    gm = GaussMI(cfg, fake_render, sh_degree=0)
    info = gm.information(params, torch.stack([v.T_world_cam for v in views]), views[0].K,
                          intr.width, intr.height)
    f = -torch.log(reliability(params))
    for c, v in enumerate(views):
        coeff = directional_coeffs(params['means'].detach(), v.T_world_cam[None, :3, 3])[0]
        fi = (coeff * f).sum(-1)
        W = _weights(params, v)
        assert torch.allclose(info[c], (W * fi).sum(-1).mean(), atol=1e-5)


def test_done_needs_two_updates_and_smooths():
    cfg = load_config(CONFIG_DIR / 'onboard.yaml').uncertainty
    cfg.done_smoothing = 0.0
    params = _small_model()
    params['reli'].data[:] = 9.0                  # all reliable
    gm = GaussMI(cfg, fake_render, sh_degree=0)
    assert gm.done(params)[2] is False            # no observations yet
    gm.updates = 2
    raw, smooth, done = gm.done(params)
    assert raw == 1.0 and done


# ── replay session ──
def _online_cfg():
    cfg = load_config(CONFIG_DIR / 'onboard.yaml')
    cfg.devices.train = 'cpu'
    cfg.strategy.type = 'none'
    cfg.camera.image_downscale = 1
    cfg.model.init.pixel_stride = 4
    cfg.train.iters_per_cycle = 5
    cfg.uncertainty.render_downscale = 1
    cfg.uncertainty.touch_min_weight = 0.0
    p = cfg.planner
    p.grid_resolution_m, p.grid_extent_m, p.depth_stride = 0.1, 8.0, 2
    p.footprint_inflation_m, p.candidate_spacing_m, p.headings = 0.2, 0.4, 4
    p.max_candidates, p.score_batch, p.min_goal_separation_m = 30, 8, 0.3
    cfg.replay.cycle_period_s = 20.0
    return cfg


def make_package(root, run_id, arm, n=12, period_s=5.0, intr=None):
    intr = intr or small_intrinsics()
    w = RunPackageWriter(root, run_id)
    t0 = 1_700_000_000 * 1_000_000_000
    stamps, lidar = [], []
    for i, (T, rgb, depth) in enumerate(scene_frames(n, intr)):
        s = t0 + int(i * period_s * 1e9)
        w.add_frame(s, rgb[:, :, ::-1], (depth * 1000).round().astype(np.uint16), T)
        stamps.append(s)
        lidar.append(T @ invert_pose(T_base_cam()) @ T_base_lidar())
    write_tum(w.tmp / 'trajectory.txt', np.array(stamps), np.array([p[:3, 3] for p in lidar]),
              np.array([rotmat_to_quat(p[:3, :3]) for p in lidar]))
    w.write_points('map.ply', room_points(6000))
    return RunPackage(w.finalize({'arm': arm, 'session_id': 's1', 'depth_scale': 0.001,
                                  'exploration_start_ns': stamps[0],
                                  'exploration_end_ns': stamps[-1]},
                                 intr, T_base_cam(), invert_pose(T_base_lidar()) @ T_base_cam()))


def test_replay_session_picks_reachable_goals(tmp_path):
    cfg = _online_cfg()
    run = make_package(tmp_path, 'r', 'teleop', n=12, period_s=5.0)
    session = PlanningSession(cfg, run.T_base_cam, render_fn=fake_render, out_dir=tmp_path / 'o',
                              generator=torch.Generator().manual_seed(0))
    decisions = session.run(ReplayTransport(run, cfg.replay.cycle_period_s, tmp_path / 'd.jsonl'))
    assert len(decisions) == 3                                   # 60 s / 20 s
    goals = [d for d in decisions if d.reason == 'goal']
    assert goals
    trav = session.grid.traversable(cfg.planner.footprint_inflation_m)
    for d in goals:
        rc, inside = session.grid.world_to_cell(np.array([d.goal[:2]]))
        assert inside[0] and trav[rc[0, 0], rc[0, 1]]
        assert d.num_candidates > 0 and np.isfinite(d.score)
        assert d.score >= d.runner_up_score
    lines = (tmp_path / 'd.jsonl').read_text().splitlines()
    assert len(lines) == len(decisions) and json.loads(lines[0])['cycle'] == 1


# ── retrain ──
def _packages(tmp_path):
    run = make_package(tmp_path / 'runs', 'run1', 'nbv')
    held = make_package(tmp_path / 'runs', 'held', 'heldout', n=10)
    write_alignment(run.root, np.eye(4), 'held', 1.0, 0.0)
    return run, held


def test_retrain_end_to_end_and_idempotent(tmp_path):
    cfg = _offline_cfg(iters=20)
    run, held = _packages(tmp_path)
    out = retrain(cfg, run.root, held.root, tmp_path / 'results' / 'run1', seed=2,
                  render_fn=fake_render)
    assert out.name == 'seed_2' and (out / 'DONE').is_file()
    m = json.loads((out / 'metrics.json').read_text())
    assert m['iters'] == 20 and m['config_sha256'] == cfg.sha256
    assert m['psnr']['n'] == m['num_heldout_views'] > 0
    assert 0 < m['observed_coverage_final'] <= 1 and 0 <= m['observed_coverage_auc'] <= 1
    assert m['path_length_m'] > 0 and m['exploration_time_s'] == pytest.approx(55.0)
    for f in ('point_cloud.ply', 'per_view.csv', 'train_log.csv', 'coverage_curve.csv',
              'config.resolved.yaml', 'config_sha256.txt', 'env.json'):
        assert (out / f).is_file()
    mtime = (out / 'metrics.json').stat().st_mtime_ns
    retrain(cfg, run.root, held.root, tmp_path / 'results' / 'run1', seed=2, render_fn=fake_render)
    assert (out / 'metrics.json').stat().st_mtime_ns == mtime        # DONE -> no-op


def test_retrain_timeout_leaves_no_result(tmp_path):
    cfg = _offline_cfg(iters=100000, limit=0.0)
    run, held = _packages(tmp_path)
    with pytest.raises(TrainingTimeout):
        retrain(cfg, run.root, held.root, tmp_path / 'res', seed=0, render_fn=fake_render)
    assert not (tmp_path / 'res' / 'seed_0').exists()


def test_retrain_rejects_wrong_reference(tmp_path):
    cfg = _offline_cfg()
    run, held = _packages(tmp_path)
    other = make_package(tmp_path / 'runs', 'other', 'heldout', n=4)
    with pytest.raises(ValueError, match='aligned to held'):
        retrain(cfg, run.root, other.root, tmp_path / 'res', 0, render_fn=fake_render)
