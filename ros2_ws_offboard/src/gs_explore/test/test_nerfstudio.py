"""export-ns / eval-splat: the Nerfstudio dataset mirrors `gs-explore train`'s split, and a
splat in Nerfstudio's normalized frame scores exactly like the same splat in ours."""

import json

import numpy as np
import pytest
import torch

from conftest import fake_render
from gs_explore.core.gaussians import load_ply, save_ply
from gs_explore.offline.nerfstudio import (CV_TO_GL, eval_splat, export_nerfstudio,
                                           load_ns_transform, to_world)
from gs_explore.offline.train_splat import train_splat
from test_jetson_train import _cfg
from test_training import make_package

pytest.importorskip('cv2')


def test_export_layout_and_split_match_train(tmp_path):
    cfg = _cfg(iters=10)
    run = make_package(tmp_path / 'runs', 'r', 'teleop', n=12)
    ds = export_nerfstudio(cfg, run.root, tmp_path / 'ns', holdout_every=4)
    meta = json.loads((ds / 'transforms.json').read_text())
    split = json.loads((ds / 'split.json').read_text())
    assert split['eval'] and split['train'] and split['config_sha256'] == cfg.sha256
    names = {f['file_path'] for f in meta['frames']}
    assert {f'images/eval_{i:06d}.png' for i in split['eval']} <= names
    assert {f'images/train_{i:06d}.png' for i in split['train']} <= names
    for f in meta['frames']:                              # OpenGL camera-to-world
        i = int(f['file_path'][-10:-4])
        assert np.allclose(np.array(f['transform_matrix']) @ CV_TO_GL, run.frames[i].T_world_cam)
        assert (ds / f['file_path']).is_file() and (ds / f['depth_file_path']).is_file()
    assert (meta['w'], meta['h']) == (run.intrinsics.width, run.intrinsics.height)
    assert (ds / 'init_points.ply').stat().st_size > 200 and (ds / 'run_splatfacto.sh').is_file()

    out = train_splat(cfg, run.root, tmp_path / 'splat', holdout_every=4, render_fn=fake_render)
    held = [r['frame_idx'] for r in json.loads((out / 'metrics.json').read_text())['per_view']]
    assert held == split['eval']                           # the same held-out keyframes
    with pytest.raises(FileExistsError):
        export_nerfstudio(cfg, run.root, ds)


def test_eval_splat_undoes_the_nerfstudio_normalization(tmp_path):
    cfg = _cfg(iters=10)
    run = make_package(tmp_path / 'runs', 'r', 'teleop', n=12)
    ds = export_nerfstudio(cfg, run.root, tmp_path / 'ns', holdout_every=4)
    splat = train_splat(cfg, run.root, tmp_path / 'splat', holdout_every=4,
                        render_fn=fake_render) / 'point_cloud.ply'
    ours = json.loads((splat.parent / 'metrics.json').read_text())

    # the same splat as Nerfstudio would export it: x' = s (x + t)
    s, t = 0.37, np.array([0.5, -1.0, 0.2])
    p = load_ply(splat, 'cpu')
    with torch.no_grad():
        p['means'].data = (p['means'].data + torch.tensor(t, dtype=torch.float32)) * s
        p['scales'].data += float(np.log(s))
    save_ply(p, tmp_path / 'ns_splat.ply')
    T = np.eye(4)[:3]
    T[:, 3] = t
    (tmp_path / 'dt.json').write_text(json.dumps({'transform': T.tolist(), 'scale': s}))

    m = eval_splat(cfg, run.root, ds, tmp_path / 'ns_splat.ply', tmp_path / 'ev',
                   tmp_path / 'dt.json', device='cpu', render_fn=fake_render)
    assert [r['frame_idx'] for r in m['per_view']] == [r['frame_idx'] for r in ours['per_view']]
    assert m['psnr_mean'] == pytest.approx(ours['psnr_mean'], abs=1e-3)
    assert m['ssim_mean'] == pytest.approx(ours['ssim_mean'], abs=1e-4)
    back = load_ply(tmp_path / 'ev' / 'point_cloud.ply', 'cpu')
    assert torch.allclose(back['means'], load_ply(splat, 'cpu')['means'], atol=1e-5)
    assert (tmp_path / 'ev' / 'cameras.json').is_file() and any((tmp_path / 'ev' / 'renders').iterdir())


def test_to_world_rejects_a_rotated_world(tmp_path):
    R = np.array([[0.0, -1, 0], [1, 0, 0], [0, 0, 1]])
    T = np.concatenate([R, np.zeros((3, 1))], 1)
    (tmp_path / 'dt.json').write_text(json.dumps({'transform': T.tolist(), 'scale': 1.0}))
    from test_training import _small_model
    with pytest.raises(ValueError, match='orientation-method none'):
        to_world(_small_model(), *load_ns_transform(tmp_path / 'dt.json'))
