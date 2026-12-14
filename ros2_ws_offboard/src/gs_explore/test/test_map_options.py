"""Map-quality options (flatten, depth_sup, prune), eval-map and map-ablation, on the CPU
stand-in renderer. Plumbing and math only; image quality needs gsplat on a GPU."""

import json
import math

import numpy as np
import pytest
import torch
import yaml

from conftest import CONFIG_DIR, fake_render
from gs_explore.core.config import load_config
from gs_explore.core.gaussians import to_parameters
from gs_explore.core.lidar import project_depth, visible_points
from gs_explore.core.trainer import Trainer, views_from_package
from gs_explore.core.visibility import anisotropy, view_stats
from rover_bag import room_points
from test_quality_options import _cpu_cfg, _views
from test_training import make_package


def _trainer(cfg, total=None):
    return Trainer(cfg, 'cpu', fake_render, total_iters=total,
                   generator=torch.Generator().manual_seed(0))


# ── config ─────────────────────────────────────────────────────────────────────

@pytest.mark.parametrize('name', ['onboard.yaml', 'onboard_proxy.yaml', 'offline.yaml',
                                  'jetson.yaml', 'jetson_hq.yaml', 'jetson_best.yaml'])
def test_shipped_configs_keep_map_options_off(name):
    cfg = load_config(CONFIG_DIR / name)
    assert not (cfg.flatten.enabled or cfg.prune.enabled or cfg.depth_sup.enabled)


def test_all_off_logs_only_the_old_terms():
    cfg = _cpu_cfg()
    tr = _trainer(cfg, 30)
    tr.add_views(_views())
    st = tr.step(5)
    assert set(st.loss_terms) <= {'photo', 'depth'} and 'photo' in st.loss_terms
    assert tr.prune_log == []


# ── flatten ────────────────────────────────────────────────────────────────────

def test_flatten_terms_values():
    cfg = _cpu_cfg()
    cfg.flatten.enabled = True
    tr = _trainer(cfg)
    s = torch.tensor([[0.01, 0.01, 0.5], [0.01, 0.02, 0.03]])      # needle (50), blob (1.5)
    tr.params = torch.nn.ParameterDict({'scales': torch.nn.Parameter(s.log())})
    t = tr._flatten_terms()
    assert float(t['flat'].detach()) == pytest.approx(100.0 * 0.01, rel=1e-5)
    assert float(t['aniso'].detach()) == pytest.approx(10.0 * (50.0 - 10.0) / 2, rel=1e-4)


def test_loss_terms_sum_to_the_loss():
    cfg = _cpu_cfg()
    cfg.flatten.enabled = True
    tr = _trainer(cfg, 30)
    tr.add_views(_views())
    st = tr.step(4)
    assert {'photo', 'flat', 'aniso'} <= set(st.loss_terms)
    assert sum(st.loss_terms.values()) == pytest.approx(st.loss_mean, rel=1e-4)


def test_flatten_shrinks_the_thinnest_axis():
    def min_axis(on):
        cfg = _cpu_cfg()
        cfg.flatten.enabled = on
        cfg.train.lr.scales = 0.05
        tr = _trainer(cfg, 40)
        tr.add_views(_views())
        tr.step(40)
        return float(torch.exp(tr.params['scales']).min(-1).values.mean())

    assert min_axis(True) < 0.5 * min_axis(False)


# ── visibility ─────────────────────────────────────────────────────────────────

def test_view_stats_counts_views_and_ignores_hidden():
    cfg = _cpu_cfg()
    tr = _trainer(cfg)
    tr.add_views(_views(8))
    n = tr.num_gaussians
    with torch.no_grad():
        tr.params['means'].data[0] = torch.tensor([0.0, 0.0, 50.0])   # above every frustum
        tr.params['opacities'].data[0] = 5.0
    vs = tr.view_counts(min_weight=1e-3)
    assert vs.views.shape == (n,) and int(vs.views[0]) == 0
    assert int((vs.views[1:] >= 1).sum()) == n - 1      # each seed is seen by its own view
    assert torch.all(vs.weight >= 0)


def test_anisotropy_3dgs_and_surfels():
    s = torch.tensor([[0.001, 0.01, 0.2]]).log()
    assert float(anisotropy(s)) == pytest.approx(20.0, rel=1e-4)
    assert float(anisotropy(s, surfel=True)) == pytest.approx(10.0, rel=1e-4)


# ── prune ──────────────────────────────────────────────────────────────────────

def _prune_cfg():
    cfg = _cpu_cfg(iters=30)
    p = cfg.prune
    p.enabled, p.min_views, p.visibility_min_weight = True, 1, 1e-3
    p.lidar_floaters, p.lidar_dist = True, 0.15
    # the 32x24 test images seed ~12 cm Gaussians (real keyframes: ~1-3 cm); scene scale is 1 m
    p.max_world_scale = 1.0
    return cfg


def test_prune_criteria_and_log():
    cfg = _prune_cfg()
    tr = _trainer(cfg, 30)
    tr.add_views(_views(8))
    tr.set_lidar_map(room_points(20000))
    with torch.no_grad():
        P = tr.params
        P['opacities'].data[0] = math.log(0.001 / 0.999)                     # a) faint
        P['means'].data[1] = torch.tensor([0.0, 0.0, 50.0])                  # b) + e) unseen floater
        P['opacities'].data[1] = 5.0
        P['scales'].data[2] = math.log(5.0)                                  # c) huge
        P['scales'].data[3] = torch.tensor([0.001, 0.001, 0.04]).log()       # d) needle (40)
    n0 = tr.num_gaussians
    tr._prune()
    e = tr.prune_log[-1]
    assert e['event'] == 'prune' and e['before'] == n0 and e['after'] == n0 - e['removed']
    assert sum(e['removed_by'].values()) == e['removed']
    assert list(e['removed_by']) == ['opacity', 'views', 'scale', 'aniso', 'lidar']
    m = e['matched']
    assert m['opacity'] >= 1 and m['views'] >= 1 and m['scale'] >= 1 and m['aniso'] >= 1
    assert m['lidar'] >= 1
    assert not torch.any(tr.params['means'][:, 2] > 10)
    assert float(torch.sigmoid(tr.params['opacities']).min()) >= cfg.prune.min_opacity


def test_prune_schedule_and_opacity_reset():
    cfg = _prune_cfg()
    p = cfg.prune
    p.every, p.start_iter, p.opacity_reset_every = 5, 5, 10
    p.min_views, p.lidar_floaters = None, False
    tr = _trainer(cfg, 30)
    tr.add_views(_views(8))
    tr.step(30)
    prunes = [e['step'] for e in tr.prune_log if e['event'] == 'prune']
    resets = [e['step'] for e in tr.prune_log if e['event'] == 'opacity_reset']
    assert prunes == [5, 10, 15, 20, 25, 30]
    assert resets == [10, 20]                  # not at 30: no interval left to recover


def test_opacity_reset_clamps_and_clears_adam():
    cfg = _prune_cfg()
    tr = _trainer(cfg, 30)
    tr.add_views(_views(8))
    tr.step(2)
    with torch.no_grad():
        tr.params['opacities'].data[:] = 3.0
    tr._reset_opacity()
    op = tr.params['opacities']
    assert float(torch.sigmoid(op).max()) <= 2 * cfg.prune.min_opacity + 1e-6
    st = tr.optimizers['opacities'].state[op]
    assert float(st['exp_avg'].abs().sum()) == 0 and float(st['exp_avg_sq'].abs().sum()) == 0


def test_prune_log_survives_checkpoint(tmp_path):
    cfg = _prune_cfg()
    tr = _trainer(cfg, 30)
    tr.add_views(_views(8))
    tr.set_lidar_map(room_points(5000))
    tr._prune()
    tr.save_checkpoint(tmp_path / 'c.pt')
    tr2 = _trainer(cfg, 30)
    tr2.add_views(_views(8))
    tr2.load_checkpoint(tmp_path / 'c.pt')
    assert tr2.prune_log == tr.prune_log


# ── LiDAR depth / depth_sup ────────────────────────────────────────────────────

def test_lidar_depth_matches_the_room(tmp_path):
    run = make_package(tmp_path, 'r', 'teleop')
    cfg = _cpu_cfg()
    cfg.depth_sup.enabled = True
    cfg.depth_sup.point_size_m = 0.1          # the test map is sparse (6000 points)
    for v in views_from_package(run, [0, 3], cfg, 'cpu'):
        ld, d = v.lidar_depth.numpy(), v.depth_np
        ok = (ld > 0) & (d > 0)
        assert ok.mean() > 0.8
        assert np.median(np.abs(ld[ok] - d[ok]) / d[ok]) < 0.07


def test_project_depth_occlusion():
    K = np.array([[20.0, 0, 15.5], [0, 20.0, 11.5], [0, 0, 1]])
    near = np.array([[x, y, 1.0] for x in np.linspace(-1, 1, 60) for y in np.linspace(-1, 1, 60)])
    far = near * [1, 1, 3.0]
    pts = np.concatenate([far, near])
    d = project_depth(pts, K, np.eye(4), 32, 24, point_size_m=0.05)
    assert np.allclose(d[d > 0], 1.0)
    vis = visible_points(pts, K, np.eye(4), 32, 24)
    assert not vis[:len(far)].any() and vis[len(far):].any()


def test_depth_sup_term(tmp_path):
    run = make_package(tmp_path, 'r', 'teleop')
    cfg = _cpu_cfg()
    cfg.depth_sup.enabled = True
    tr = _trainer(cfg, 30)
    tr.add_views(views_from_package(run, list(range(8)), cfg, 'cpu'))
    st = tr.step(3)
    assert st.loss_terms.get('depth_sup', 0) > 0


# ── eval-map / map-ablation ────────────────────────────────────────────────────

def _base_yaml(tmp_path):
    d = yaml.safe_load((CONFIG_DIR / 'jetson.yaml').read_text())
    d['devices']['train'] = 'cpu'
    d['strategy'] = {'type': 'none', 'params': {}}
    d['camera']['image_downscale'] = 1
    d['model']['init']['pixel_stride'] = 4
    d['keyframes']['min_laplacian_var'] = None
    d['train'].update(iters=20, sh_degree_interval=10)
    d['eval'].update(pose_refine_iters=0, metrics=['psnr', 'ssim'])
    d['prune'] = {'every': 5, 'start_iter': 5, 'min_views': 1, 'visibility_min_weight': 1e-3,
                  'max_world_scale': 1.0}      # see _prune_cfg
    path = tmp_path / 'base.yaml'
    path.write_text(yaml.safe_dump(d))
    return path


def test_eval_map_end_to_end(tmp_path, monkeypatch):
    pytest.importorskip('matplotlib')
    from gs_explore.offline import eval_map as em
    from gs_explore.offline.train_splat import train_splat

    monkeypatch.setattr(em, 'TOPDOWN_PX', 40)
    run = make_package(tmp_path / 'runs', 'r', 'teleop', n=16)
    cfg = load_config(_base_yaml(tmp_path))
    out = train_splat(cfg, run.root, tmp_path / 'splat', holdout_every=8, render_fn=fake_render)
    assert json.loads((out / 'metrics.json').read_text())['holdout_every'] == 8
    # 20 stand-in iterations leave seeds near their 0.1 start opacity: lower the geometry cut
    m = em.eval_map(cfg, run.root, out, tmp_path / 'eval', lpips=False, min_opacity=0.05,
                    render_fn=fake_render)
    assert m['num_test_views'] == 2 and m['holdout_every'] == 8
    for k in ('psnr_mean', 'psnr_cc_mean'):
        assert np.isfinite(m['photometric'][k])
    assert m['geometry']['chamfer_m'] is not None and m['geometry_visible']['num_ref'] > 0
    assert 0 <= m['gaussians']['pct_seen_lt3_views'] <= 100
    for f in ('topdown_overlay', 'side_overlay', 'topdown_render', 'topdown_view_count', 'histograms'):
        assert (tmp_path / 'eval' / 'figures' / f'{f}.png').is_file()
    assert '| metric | value |' in (tmp_path / 'eval' / 'metrics.md').read_text()
    with pytest.raises(ValueError):                      # a different split than trained
        em.eval_map(cfg, run.root, out, tmp_path / 'e2', holdout_every=4, lpips=False,
                    render_fn=fake_render)


def test_map_ablation_configs_differ_only_in_switches(tmp_path):
    from gs_explore.offline.map_ablation import ARMS, write_configs

    def without_switches(d):
        for sec in ('flatten', 'prune', 'depth_sup'):
            d[sec].pop('enabled')
        d['prune'].pop('lidar_floaters', None)
        return d

    paths = write_configs(_base_yaml(tmp_path), list(ARMS), tmp_path / 'c', None)
    base = without_switches(yaml.safe_load(paths['baseline'].read_text()))
    for arm, p in paths.items():
        d = yaml.safe_load(p.read_text())
        for sec in ('flatten', 'prune', 'depth_sup'):
            assert d[sec]['enabled'] == bool(ARMS[arm].get(sec, False))
        assert d['prune'].get('lidar_floaters', False) == (arm == 'full')
        assert without_switches(d) == base
    short = write_configs(_base_yaml(tmp_path), ['prune'], tmp_path / 's', 10)
    c = load_config(short['prune'])
    assert c.train.iters == 10 and c.prune.every == 2 and c.prune.start_iter == 2


def test_map_ablation_end_to_end_and_resumes(tmp_path, monkeypatch):
    pytest.importorskip('matplotlib')
    from gs_explore.offline import eval_map as em
    from gs_explore.offline.map_ablation import run_ablation

    monkeypatch.setattr(em, 'TOPDOWN_PX', 40)
    run = make_package(tmp_path / 'runs', 'r', 'teleop', n=16)
    arms = ['baseline', 'flatten_prune_depth']
    out = tmp_path / 'abl'
    assert run_ablation(_base_yaml(tmp_path), str(run.root), out, arms, None, lpips=False,
                        render_fn=fake_render) == 0
    table = (out / 'results.md').read_text()
    assert '| baseline |' in table and '| flatten_prune_depth |' in table
    res = json.loads((out / 'results.json').read_text())
    assert res[1]['train']['prune']['prune_steps'] >= 1
    mtime = (out / 'baseline' / 'train' / 'point_cloud.ply').stat().st_mtime
    assert run_ablation(_base_yaml(tmp_path), str(run.root), out, arms, None, lpips=False,
                        render_fn=fake_render) == 0
    assert (out / 'baseline' / 'train' / 'point_cloud.ply').stat().st_mtime == mtime


def test_map_ablation_store_mode(tmp_path, monkeypatch):
    """One arm per call (as one Indexed Job pod), a directory as the store."""
    pytest.importorskip('matplotlib')
    import shutil

    from gs_explore.offline import eval_map as em
    from gs_explore.offline.map_ablation import run_ablation

    monkeypatch.setattr(em, 'TOPDOWN_PX', 40)
    store = tmp_path / 'store'
    run = make_package(tmp_path / 'runs', 'r', 'teleop', n=16)
    shutil.copytree(run.root, store / 'runs' / 'r')
    base = _base_yaml(tmp_path)
    for arm in ('baseline', 'flatten'):
        assert run_ablation(base, 'r', None, [arm], None, lpips=False, store_url=str(store),
                            scratch=tmp_path / f'scratch_{arm}', render_fn=fake_render) == 0
    table = (store / 'ablation' / 'r' / 'results.md').read_text()
    assert '| baseline |' in table and '| flatten |' in table           # the last pod's table
    assert (store / 'ablation' / 'r' / 'flatten' / 'eval' / 'DONE').is_file()
