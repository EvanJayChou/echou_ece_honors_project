"""The offline splat-quality options (all default off): model.rasterize_mode antialiased,
train.pose_opt, train.appearance affine and model.type 2dgs. CPU stand-in renderers."""

import json
import math

import numpy as np
import pytest
import torch
import yaml

from conftest import CONFIG_DIR, fake_render, fake_render_2dgs, scene_frames, small_intrinsics
from gs_explore.core.config import ConfigError, load_config
from gs_explore.core.gaussians import surfel_quats
from gs_explore.core.metrics import fit_affine_color, psnr
from gs_explore.core.render import (ModelSpec, model_render_fn, read_model_spec,
                                    write_model_spec)
from gs_explore.core.selftest import run_selftest
from gs_explore.core.trainer import (Trainer, make_view, pose_correction, rigid_inverse,
                                     rotation_6d_to_matrix)
from gs_explore.offline.train_splat import train_splat
from test_training import make_package

ALL_CONFIGS = ('onboard.yaml', 'onboard_proxy.yaml', 'offline.yaml', 'jetson.yaml', 'jetson_hq.yaml')


def _write(tmp_path, base, edit, name='c.yaml'):
    data = yaml.safe_load((CONFIG_DIR / base).read_text())
    edit(data)
    path = tmp_path / name
    path.write_text(yaml.safe_dump(data))
    return path


def _cpu_cfg(iters=30, **model):
    cfg = load_config(CONFIG_DIR / 'jetson.yaml', expect_mode='offline')
    cfg.devices.train = 'cpu'
    cfg.strategy.type = 'none'
    cfg.camera.image_downscale = 1
    cfg.model.init.pixel_stride = 4
    cfg.keyframes.min_laplacian_var = None
    cfg.train.iters = iters
    cfg.train.sh_degree_interval = 10
    for k, v in model.items():
        setattr(cfg.model, k, v)
    return cfg


class Recorder:
    """Wraps a stand-in rasterizer and records the keyword arguments of every call."""

    def __init__(self, fn):
        self.fn, self.calls = fn, []

    def __call__(self, **kw):
        self.calls.append({k: v for k, v in kw.items() if isinstance(v, (str, bool, int, type(None)))})
        return self.fn(**kw)


def _views(n=8, intr=None):
    intr = intr or small_intrinsics()
    return [make_view(rgb, depth, intr, T, 1, 'cpu', i) for i, (T, rgb, depth) in
            enumerate(scene_frames(n, intr))]


# ── config ─────────────────────────────────────────────────────────────────────

@pytest.mark.parametrize('name', ALL_CONFIGS)
def test_shipped_configs_keep_every_option_off(name):
    cfg = load_config(CONFIG_DIR / name)
    assert (cfg.model.type, cfg.model.rasterize_mode) == ('3dgs', 'classic')
    assert cfg.train.pose_opt is False and cfg.train.appearance == 'none'


@pytest.mark.parametrize('edit', [
    lambda d: d['model'].update(type='2dgs'),
    lambda d: d['model'].update(rasterize_mode='antialiased'),
    lambda d: d['train'].update(pose_opt=True),
    lambda d: d['train'].update(appearance='affine'),
])
def test_online_mode_rejects_offline_only_options(tmp_path, edit):
    with pytest.raises(ConfigError, match='offline-only'):
        load_config(_write(tmp_path, 'onboard.yaml', edit))


def test_2dgs_config_rules(tmp_path):
    def twodgs(*extra):
        def edit(d):
            d['model']['type'] = '2dgs'
            d['strategy'] = {'type': 'default', 'params': {}}
            for section, key, value in extra:
                d[section][key] = value
        return edit

    cfg = load_config(_write(tmp_path, 'jetson_hq.yaml', twodgs()))
    assert cfg.model.type == '2dgs'
    with pytest.raises(ConfigError, match='MCMC'):
        load_config(_write(tmp_path, 'jetson_hq.yaml', lambda d: d['model'].update(type='2dgs')))
    with pytest.raises(ConfigError, match='antialiased'):
        load_config(_write(tmp_path, 'jetson_hq.yaml', twodgs(('model', 'rasterize_mode', 'antialiased'))))
    with pytest.raises(ConfigError, match='key_for_gradient'):
        load_config(_write(tmp_path, 'jetson_hq.yaml',
                           twodgs(('strategy', 'params', {'key_for_gradient': 'means2d'}))))
    with pytest.raises(ConfigError, match='model.type'):
        load_config(_write(tmp_path, 'jetson_hq.yaml', lambda d: d['model'].update(type='nerf')))
    with pytest.raises(ConfigError, match='appearance'):
        load_config(_write(tmp_path, 'jetson_hq.yaml', lambda d: d['train'].update(appearance='grid')))


# ── model.json and rasterizer dispatch ─────────────────────────────────────────

def test_model_spec_sidecar(tmp_path):
    ply = tmp_path / 'point_cloud.ply'
    assert read_model_spec(ply) == ModelSpec()                      # no model.json: 3dgs / classic
    write_model_spec(ModelSpec('3dgs', 'antialiased'), ply, 1)
    assert read_model_spec(ply) == ModelSpec('3dgs', 'antialiased')
    assert json.loads((tmp_path / 'model.json').read_text())['sh_degree'] == 1
    with pytest.raises(ValueError):
        ModelSpec('2dgs', 'antialiased')


def test_render_fn_dispatch():
    assert model_render_fn(ModelSpec(), fake_render) is fake_render  # classic: untouched
    rec = Recorder(fake_render)
    v = _views(1)[0]
    kw = dict(means=torch.zeros((2, 3)) + torch.tensor([0.0, 0.0, 1.0]), quats=torch.ones((2, 4)),
              scales=torch.full((2, 3), 0.1), opacities=torch.full((2,), 0.5),
              colors=torch.zeros((2, 1, 3)), viewmats=v.viewmat[None], Ks=v.K[None],
              width=v.width, height=v.height, sh_degree=0)
    model_render_fn(ModelSpec('3dgs', 'antialiased'), rec)(**kw)
    assert rec.calls[-1]['rasterize_mode'] == 'antialiased'
    # 2dgs: the strict stand-in would raise on rasterize_mode; the wrapper drops it and
    # folds the 7-tuple into (colors, alphas, info)
    out, alphas, info = model_render_fn(ModelSpec('2dgs'), fake_render_2dgs)(
        rasterize_mode='classic', render_mode='RGB+D', distloss=True, **kw)
    assert out.shape[-1] == 4 and alphas.shape[-1] == 1
    for k in ('2dgs_normals', '2dgs_normals_from_depth', '2dgs_distort', '2dgs_median', 'gradient_2dgs'):
        assert k in info


# ── 4: anti-aliased rasterization ──────────────────────────────────────────────

def test_antialiased_is_used_in_training_eval_and_viewer(tmp_path):
    from gs_explore.viewer import SplatView

    run = make_package(tmp_path / 'runs', 'r', 'teleop', n=12)
    cfg = _cpu_cfg(rasterize_mode='antialiased')
    cfg.eval.pose_refine_iters = 3
    rec = Recorder(fake_render)
    out = train_splat(cfg, run.root, tmp_path / 's', holdout_every=4, checkpoint_every=10,
                      render_fn=rec)
    assert rec.calls and all(c.get('rasterize_mode') == 'antialiased' for c in rec.calls)
    assert read_model_spec(out / 'point_cloud.ply') == ModelSpec('3dgs', 'antialiased')
    m = json.loads((out / 'metrics.json').read_text())
    assert m['model'] == {'type': '3dgs', 'rasterize_mode': 'antialiased'}

    viewer_rec = Recorder(fake_render)
    view = SplatView(out / 'point_cloud.ply', 'cpu', viewer_rec)
    cam = json.loads((out / 'cameras.json').read_text())[0]
    view.render(np.asarray(cam['T_world_cam']), math.radians(60), 32, 24)
    assert viewer_rec.calls[-1]['rasterize_mode'] == 'antialiased'


def test_eval_splat_and_proxy_eval_follow_model_json(tmp_path):
    from gs_explore.offline.nerfstudio import eval_splat, export_nerfstudio
    from gs_explore.offline.proxy_eval import proxy_eval

    pytest.importorskip('cv2')
    run = make_package(tmp_path / 'runs', 'r', 'teleop', n=12)
    cfg = _cpu_cfg(rasterize_mode='antialiased')
    splat = train_splat(cfg, run.root, tmp_path / 's', holdout_every=4,
                        render_fn=fake_render) / 'point_cloud.ply'
    ds = export_nerfstudio(cfg, run.root, tmp_path / 'ns', holdout_every=4)
    rec = Recorder(fake_render)
    m = eval_splat(cfg, run.root, ds, splat, tmp_path / 'ev', device='cpu', render_fn=rec)
    assert rec.calls[-1]['rasterize_mode'] == 'antialiased'
    assert read_model_spec(tmp_path / 'ev' / 'point_cloud.ply').rasterize_mode == 'antialiased'
    assert m['psnr_cc_mean'] >= m['psnr_mean'] - 1e-6

    write_model_spec(ModelSpec('2dgs'), splat)
    online = load_config(CONFIG_DIR / 'onboard.yaml')
    with pytest.raises(ValueError, match='2dgs'):
        proxy_eval(online, run.root, splat, tmp_path / 'pe', render_fn=fake_render, device='cpu')


# ── 2: camera pose refinement ──────────────────────────────────────────────────

def test_pose_correction_matches_gsplat_camera_opt_module():
    assert torch.allclose(pose_correction(torch.zeros(9)), torch.eye(4))
    d = torch.tensor([0.01, -0.02, 0.03, 0.0, 0.05, 0.0, -0.05, 1.0, 0.0])
    C = pose_correction(d)
    R = rotation_6d_to_matrix(d[3:] + torch.tensor([1.0, 0, 0, 0, 1, 0]))
    assert torch.allclose(C[:3, :3], R) and torch.allclose(C[:3, 3], d[:3])
    assert torch.allclose(R @ R.T, torch.eye(3), atol=1e-6)
    T = torch.tensor(_views(1)[0].T_np, dtype=torch.float32) @ C
    assert torch.allclose(rigid_inverse(T), torch.linalg.inv(T), atol=1e-5)


def test_pose_opt_off_by_default_and_identity_at_start():
    cfg = _cpu_cfg()
    a = Trainer(cfg, 'cpu', fake_render, total_iters=20, generator=torch.Generator().manual_seed(0))
    a.add_views(_views())
    cfg_p = _cpu_cfg()
    cfg_p.train.pose_opt = True
    b = Trainer(cfg_p, 'cpu', fake_render, total_iters=20, generator=torch.Generator().manual_seed(0))
    b.add_views(_views())
    assert a.pose_deltas is None and b.pose_deltas.shape == (8, 9)
    la, _ = a._loss(0, a.views[0])
    lb, _ = b._loss(0, b.views[0])
    assert torch.allclose(la, lb, atol=1e-6)                 # zero correction = no change
    b.step(15)
    assert b.pose_deltas.abs().sum() > 0                    # gradients reach the poses
    assert b.view_optimizers['pose'].param_groups[0]['weight_decay'] == cfg_p.train.pose_opt_reg


def _corrected_cfg(iters=20):
    cfg = _cpu_cfg(iters=iters)
    cfg.train.pose_opt = True
    cfg.train.pose_opt_lr = 1e-3                               # visible in 20 steps
    cfg.train.appearance = 'affine'
    return cfg


def test_per_view_corrections_resume_exactly(tmp_path):
    def trainer():
        t = Trainer(_corrected_cfg(), 'cpu', fake_render, total_iters=20,
                    generator=torch.Generator().manual_seed(0))
        t.add_views(_views())
        return t

    straight = trainer()
    straight.step(20)
    first = trainer()
    first.step(10)
    first.save_checkpoint(tmp_path / 'ck.pt')
    resumed = trainer()
    resumed.load_checkpoint(tmp_path / 'ck.pt')
    resumed.step(10)
    assert torch.allclose(straight.pose_deltas, resumed.pose_deltas, atol=1e-7)
    assert torch.allclose(straight.color_deltas, resumed.color_deltas, atol=1e-7)
    assert torch.allclose(straight.params['means'], resumed.params['means'], atol=1e-7)
    other = Trainer(_cpu_cfg(), 'cpu', fake_render, total_iters=20)
    other.add_views(_views())
    with pytest.raises(ValueError):                         # different config: refused
        other.load_checkpoint(tmp_path / 'ck.pt')


def test_pose_opt_writes_refined_cameras_and_reports_both_metrics(tmp_path):
    run = make_package(tmp_path / 'runs', 'r', 'teleop', n=12)
    cfg = _corrected_cfg()
    cfg.eval.pose_refine_iters = 3
    full = train_splat(cfg, run.root, tmp_path / 'full', holdout_every=4, checkpoint_every=20,
                       render_fn=fake_render)
    a = torch.load(full / 'checkpoint.pt', weights_only=False)
    cams = json.loads((full / 'cameras.json').read_text())
    C = pose_correction(a['view_params']['pose'].double()).numpy()
    from gs_explore.core.runpkg import RunPackage
    from gs_explore.core.keyframes import KeyframeSelector, select_keyframes, split_holdout
    pkg = RunPackage(run.root)
    train_idx, _ = split_holdout(select_keyframes(pkg.poses(), KeyframeSelector.from_cfg(cfg.keyframes)), 4)
    for j, i in enumerate(train_idx):
        assert np.allclose(cams[j]['T_world_cam'], pkg.frames[i].T_world_cam @ C[j], atol=1e-6)
    m = json.loads((full / 'metrics.json').read_text())
    assert m['pose_correction']['trans_mm_max'] > 0
    for k in ('psnr_mean', 'psnr_cc_mean', 'psnr_pr_mean', 'psnr_pr_cc_mean', 'ssim_pr_cc_mean'):
        assert m[k] is not None and np.isfinite(m[k]), k
    assert m['headline'] == 'psnr_pr_cc_mean'
    assert all('pose_delta_mm' in r for r in m['per_view'])


# ── 3: per-image exposure / white balance ──────────────────────────────────────

def test_fit_affine_color_recovers_an_affine_transform():
    g = torch.Generator().manual_seed(0)
    img = torch.rand((24, 32, 3), generator=g) * 0.6 + 0.2
    A = torch.tensor([[0.7, 0.05, 0.0], [0.0, 1.2, 0.0], [0.05, 0.0, 0.6]])
    ref = img @ A.T + torch.tensor([0.05, -0.08, 0.15])
    assert psnr(img, ref) < 25
    assert psnr(fit_affine_color(img, ref), ref) > 60


def test_appearance_learns_per_view_exposure():
    cfg = _cpu_cfg()
    cfg.train.appearance = 'affine'
    cfg.train.appearance_lr = 0.05
    cfg.train.appearance_reg = 1e-4
    views = _views(8)
    for v in views[::2]:                                    # every other view 0.6x exposure
        v.rgb = (v.rgb.float() * 0.6).round().to(torch.uint8)
    t = Trainer(cfg, 'cpu', fake_render, total_iters=400, generator=torch.Generator().manual_seed(0))
    t.add_views(views)
    t.step(400)
    gain = (torch.eye(3) + t.color_deltas.detach()[:, :, :3]).diagonal(dim1=-2, dim2=-1).mean(-1)
    assert gain[::2].mean() < gain[1::2].mean() - 0.1
    lr = t.view_optimizers['color'].param_groups[0]['lr']
    warm = 0.01 + 0.99 * 399 / 1000                         # linear warm-up over 1000 steps,
    assert math.isclose(lr, 0.05 * warm * 0.01 ** (399 / 400), rel_tol=1e-6)   # times decay
    assert t.correction_stats()['color_correction']['gain_min'] < 1.0


def test_appearance_is_training_only():
    cfg = _cpu_cfg()
    cfg.train.appearance = 'affine'
    t = Trainer(cfg, 'cpu', fake_render, total_iters=10, generator=torch.Generator().manual_seed(0))
    t.add_views(_views(4))
    with torch.no_grad():
        t.color_deltas[:, :, :3] = -0.5                     # a strong (training) transform
    v = t.views[0]
    raw, _, _ = t.render(v.viewmat[None], v.K[None], v.width, v.height)
    off = Trainer(_cpu_cfg(), 'cpu', fake_render, total_iters=10)
    off.params = t.params
    same, _, _ = off.render(v.viewmat[None], v.K[None], v.width, v.height)
    assert torch.equal(raw, same)                           # render() never applies it


# ── 1: 2D Gaussian splatting ───────────────────────────────────────────────────

def test_surfel_quats_lie_on_the_observed_surface():
    intr = small_intrinsics(64, 48)
    # camera 25 cm above a floor at z = 0, looking forward and 20 deg down (rover-like)
    a = math.radians(20)
    R_body = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    tilt = np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])
    T = np.eye(4)
    T[:3, :3] = tilt @ R_body
    T[:3, 3] = [0, 0, 0.25]
    v, u = np.mgrid[0:intr.height, 0:intr.width]
    d = np.stack([(u - intr.cx) / intr.fx, (v - intr.cy) / intr.fy, np.ones_like(u, float)], -1)
    dw = d @ T[:3, :3].T
    t = np.where(dw[..., 2] < -1e-6, -0.25 / np.minimum(dw[..., 2], -1e-6), 0.0)
    depth = (t * d[..., 2]).astype(np.float32)               # z-depth of the floor, 0 above horizon
    vv, uu = np.array([40, 44, 30]), np.array([10, 32, 50])
    q = surfel_quats(depth, intr.K(), T, vv, uu)
    w, x, y, z = q.T
    normal_z = 1 - 2 * (x * x + y * y)                       # world z of the surfel's normal
    assert np.allclose(normal_z, 1.0, atol=1e-3)             # flat on the floor, facing up
    # no depth around the pixel: faces the camera instead
    q2 = surfel_quats(np.zeros_like(depth), intr.K(), T, np.array([24]), np.array([32]))
    w, x, y, z = q2[0]
    n = np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])
    ray = np.array([(32 - intr.cx) / intr.fx, (24 - intr.cy) / intr.fy, 1.0])
    assert np.allclose(n, -(T[:3, :3] @ ray) / np.linalg.norm(ray), atol=1e-5)


def _twodgs_cfg(iters=12, strategy='none'):
    cfg = _cpu_cfg(iters=iters, type='2dgs')
    cfg.strategy.type = strategy
    cfg.strategy.params = {}
    cfg.train.loss.normal_start_iter = 4
    cfg.train.loss.dist_start_iter = 2
    return cfg


def test_2dgs_trains_with_normal_and_distortion_losses(tmp_path):
    cfg = _twodgs_cfg()
    t = Trainer(cfg, 'cpu', fake_render_2dgs, total_iters=12, generator=torch.Generator().manual_seed(0))
    t.add_views(_views())
    assert not torch.allclose(t.params['quats'], torch.tensor([1.0, 0, 0, 0]).expand_as(t.params['quats']))
    terms = []
    orig = t._2dgs_regularizers

    def spy(alphas, info):
        out = orig(alphas, info)
        terms.append((t.step_count, float(out.detach())))
        return out
    t._2dgs_regularizers = spy
    st = t.step(12)
    assert np.isfinite(st.loss_mean)
    assert all(v == 0.0 for s, v in terms if s <= 2)         # both off until their start step
    assert all(v > 0.0 for s, v in terms if s > 4)
    assert t.params['quats'].grad is None and t.optimizers['quats'].state   # quats are trained


def test_2dgs_train_and_view_end_to_end(tmp_path):
    from gs_explore.viewer import SplatView

    run = make_package(tmp_path / 'runs', 'r', 'teleop', n=12)
    out = train_splat(_twodgs_cfg(iters=10), run.root, tmp_path / 's', holdout_every=4,
                      render_fn=fake_render_2dgs)
    assert read_model_spec(out / 'point_cloud.ply') == ModelSpec('2dgs')
    m = json.loads((out / 'metrics.json').read_text())
    assert m['model']['type'] == '2dgs' and m['psnr_mean'] > 0
    view = SplatView(out / 'point_cloud.ply', 'cpu', fake_render_2dgs)            # strict stand-in: right rasterizer
    cam = json.loads((out / 'cameras.json').read_text())[0]
    for mode in ('RGB', 'Depth', 'Opacity'):
        assert view.render(np.asarray(cam['T_world_cam']), 1.0, 32, 24, mode).shape == (24, 32, 3)


def test_2dgs_default_strategy_densifies_under_the_cap():
    pytest.importorskip('gsplat.strategy')    # gsplat's Python code; no CUDA needed for this
    cfg = _twodgs_cfg(iters=12, strategy='default')
    cfg.strategy.params = {'refine_start_iter': 2, 'refine_every': 3, 'refine_stop_iter': 100,
                           'grow_grad2d': 1e-12, 'reset_every': 1000}
    cfg.train.packed = False                  # the stand-in renders unpacked (dense) only
    t = Trainer(cfg, 'cpu', fake_render_2dgs, total_iters=12, generator=torch.Generator().manual_seed(0))
    t.add_views(_views())
    assert t.strategy.key_for_gradient == 'gradient_2dgs'
    n0 = t.num_gaussians
    cfg.model.max_gaussians = n0 + 10
    t.step(12)
    assert t.num_gaussians <= cfg.model.max_gaussians and t.capped > 0


def test_selftest_runs_every_option():
    cfg = _cpu_cfg(rasterize_mode='antialiased')
    cfg.train.pose_opt, cfg.train.appearance = True, 'affine'
    res = run_selftest(cfg, 'cpu', iters=40, n_views=6, width=32, height=24,
                       render_fn=fake_render, psnr_floor=0.0, n_gaussians=300)
    assert res['iters'] == 40 and res['rasterize_mode'] == 'antialiased'
    res = run_selftest(_twodgs_cfg(), 'cpu', iters=40, n_views=6, width=32, height=24,
                       render_fn=fake_render_2dgs, gt_render_fn=fake_render, psnr_floor=0.0,
                       n_gaussians=300)
    # (its regularizers switch on mid-run, so the total loss need not fall here)
    assert res['model'] == '2dgs' and res['iters'] == 40 and np.isfinite(res['psnr_mean'])


def test_jetson_best_differs_from_jetson_hq_only_in_the_options():
    """Same keyframes, held-out frames, resolution, capacity and budget as the baseline."""
    hq = load_config(CONFIG_DIR / 'jetson_hq.yaml').to_dict()
    best = load_config(CONFIG_DIR / 'jetson_best.yaml').to_dict()
    for section in ('keyframes', 'camera', 'export', 'align'):
        assert best[section] == hq[section], section
    for key in ('model', 'train'):
        a = {k: v for k, v in hq[key].items() if k not in ('type', 'rasterize_mode', 'pose_opt',
             'pose_opt_lr', 'pose_opt_reg', 'appearance', 'appearance_lr', 'appearance_reg')}
        b = {k: v for k, v in best[key].items() if k in a}
        assert a == b, key
    if best['model']['type'] == '3dgs':
        assert best['strategy'] == hq['strategy']
    assert {k: v for k, v in best['eval'].items() if k != 'pose_refine_iters'} == \
        {k: v for k, v in hq['eval'].items() if k != 'pose_refine_iters'}
