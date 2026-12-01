"""`train` (resumable splat building) and `selftest`, on the CPU stand-in renderer."""

import csv
import json

import pytest

from conftest import CONFIG_DIR, fake_render
from gs_explore.core.config import load_config
from gs_explore.core.selftest import run_selftest
from gs_explore.core.trainer import TrainingTimeout
from gs_explore.offline.train_splat import split_holdout, train_splat
from test_training import make_package


def _cfg(iters=30):
    cfg = load_config(CONFIG_DIR / 'jetson.yaml', expect_mode='offline')
    cfg.devices.train = 'cpu'
    cfg.strategy.type = 'none'
    cfg.camera.image_downscale = 1
    cfg.model.init.pixel_stride = 4
    cfg.keyframes.min_laplacian_var = None
    cfg.train.iters = iters
    cfg.train.sh_degree_interval = 10
    return cfg


def test_jetson_config_shares_the_keyframe_rule():
    j = load_config(CONFIG_DIR / 'jetson.yaml')
    o = load_config(CONFIG_DIR / 'offline.yaml')
    assert (j.keyframes.min_translation_m, j.keyframes.min_rotation_rad) == \
        (o.keyframes.min_translation_m, o.keyframes.min_rotation_rad)
    assert j.strategy.params['cap_max'] <= j.model.max_gaussians


def test_split_holdout():
    assert split_holdout(list(range(10)), 4) == ([0, 1, 2, 4, 5, 6, 8, 9], [3, 7])
    assert split_holdout([1, 2, 3], 0) == ([1, 2, 3], [])


def test_train_outputs_and_done(tmp_path):
    run = make_package(tmp_path / 'runs', 'r', 'teleop', n=12)
    out = train_splat(_cfg(), run.root, tmp_path / 'splat', holdout_every=4,
                      checkpoint_every=10, render_fn=fake_render)
    for f in ('point_cloud.ply', 'checkpoint.pt', 'metrics.json', 'train_log.csv', 'DONE',
              'config.resolved.yaml'):
        assert (out / f).is_file(), f
    m = json.loads((out / 'metrics.json').read_text())
    assert m['iters'] == 30 and m['num_test_views'] == 3 and m['psnr_mean'] > 0
    assert len(list((out / 'renders').glob('*.png'))) == 3
    with open(out / 'train_log.csv') as fh:
        assert [int(r['step']) for r in csv.DictReader(fh)] == [10, 20, 30]


def test_train_resumes_from_checkpoint(tmp_path):
    run = make_package(tmp_path / 'runs', 'r', 'teleop', n=12)
    cfg = _cfg(iters=30)
    cfg.train.wall_clock_limit_s = 0.0                     # stop after the first chunk
    with pytest.raises(TrainingTimeout):
        train_splat(cfg, run.root, tmp_path / 's', checkpoint_every=10, render_fn=fake_render)
    assert (tmp_path / 's' / 'checkpoint.pt').is_file() is False   # nothing trained yet
    cfg.train.wall_clock_limit_s = 3600.0
    train_splat(cfg, run.root, tmp_path / 's', checkpoint_every=10, iters=10,
                render_fn=fake_render)
    import shutil
    shutil.rmtree(tmp_path / 's' / 'renders')
    (tmp_path / 's' / 'DONE').unlink()
    out = train_splat(cfg, run.root, tmp_path / 's', checkpoint_every=10, iters=30,
                      render_fn=fake_render)
    with open(out / 'train_log.csv') as fh:
        steps = [int(r['step']) for r in csv.DictReader(fh)]
    assert steps == [10, 20, 30]                          # continued from 10, not from 0
    assert json.loads((out / 'metrics.json').read_text())['iters'] == 30


def test_selftest_plumbing():
    cfg = _cfg()
    res = run_selftest(cfg, 'cpu', iters=60, n_views=6, width=32, height=24,
                       render_fn=fake_render, psnr_floor=0.0, n_gaussians=300)
    # The pass criterion (loss halved, PSNR floor) is calibrated for real gsplat; on the
    # stand-in renderer only check that training runs and the report is complete.
    assert res['iters'] == 60 and res['loss_last'] < res['loss_first']
    for k in ('device', 'iters_per_s', 'num_gaussians', 'psnr_mean', 'passed'):
        assert k in res
