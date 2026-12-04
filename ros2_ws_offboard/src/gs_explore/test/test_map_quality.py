"""Map-quality controls: depth-edge filtering, seeding only what the map doesn't explain,
pruning faint Gaussians at the cap, shape limits, keyframe cameras for the viewer."""

import json
import math

import numpy as np
import pytest
import torch

from conftest import CONFIG_DIR, R_LINK_FROM_OPTICAL
from gs_explore.core.config import ConfigError, load_config
from gs_explore.core.geometry import drop_depth_edges
from test_training import _offline_cfg, _trainer, _views


def test_drop_depth_edges():
    d = np.full((10, 12), 2.0, np.float32)
    d[:, 6:] = 4.0                                    # a step: foreground | background
    d[0, 0] = 0.0                                     # invalid stays invalid, isn't an edge
    out = drop_depth_edges(d, 0.05)
    assert (out[:, 5:7] == 0).all()                   # both sides of the step
    assert (out[:, :5][1:] == 2.0).all() and (out[:, 7:] == 4.0).all()
    assert out[0, 0] == 0 and out[0, 1] == 2.0        # a hole doesn't make its neighbors edges
    assert np.array_equal(drop_depth_edges(np.full((4, 4), 3.0, np.float32), 0.05),
                          np.full((4, 4), 3.0, np.float32))


def test_seed_mask_skips_what_the_map_explains():
    cfg = _offline_cfg()
    cfg.model.init.opacity = 0.99                     # the stand-in renderer's alpha is soft
    cfg.model.init.seed_mask_alpha = 0.3
    tr = _trainer(cfg)
    v = _views(cfg, 1)[0]
    first = tr.add_views([v])
    again = tr.add_views(_views(cfg, 1))              # the same view again: mostly explained
    assert first > 0 and again < 0.5 * first
    assert tr.seed_stats['masked_out'] > 0 and tr.seed_stats['seeded'] == first + again


def test_prune_faint_makes_room_at_the_cap():
    cfg = _offline_cfg()
    cfg.model.max_gaussians = 100
    cfg.model.prune_opacity = 0.5                     # init opacity 0.1: every Gaussian is faint
    tr = _trainer(cfg)
    vs = _views(cfg, 6)
    tr.add_views(vs[:3])
    assert tr.num_gaussians == 100
    tr.step(2)
    added = tr.add_views(vs[3:])
    assert added > 0 and tr.num_gaussians <= 100
    assert tr.seed_stats['pruned'] > 0
    for name, opt in tr.optimizers.items():           # optimizer state still lines up
        p = tr.params[name]
        assert opt.param_groups[0]['params'][0] is p
        st = opt.state.get(p, {})
        if st:
            assert st['exp_avg'].shape == p.shape
    assert tr.params["reli"].shape[0] == tr.num_gaussians
    tr.step(2)


def test_without_prune_seeds_beyond_cap_are_counted():
    cfg = _offline_cfg()
    cfg.model.max_gaussians = 100
    tr = _trainer(cfg)
    tr.add_views(_views(cfg, 4))
    assert tr.num_gaussians == 100 and tr.seed_stats['dropped_at_cap'] > 0


def test_shape_limits():
    cfg = _offline_cfg()
    cfg.model.max_scale_m = 0.2
    cfg.model.max_anisotropy = 4.0
    tr = _trainer(cfg)
    tr.add_views(_views(cfg, 3))
    with torch.no_grad():
        tr.params['scales'][0] = torch.log(torch.tensor([1.0, 0.01, 0.01]))    # a needle
        tr.params['scales'][1] = torch.log(torch.tensor([0.1, 0.1, 0.001]))    # a disc
    tr.step(1)
    s = torch.exp(tr.params['scales'].detach())
    assert s.max() <= 0.2 + 1e-6
    srt = s.sort(dim=1).values
    assert (srt[:, 2] <= 4.0 * srt[:, 1] * (1 + 1e-4)).all()
    assert srt[1, 0] < 0.01                            # discs stay flat


def test_config_validation(tmp_path):
    base = (CONFIG_DIR / 'onboard.yaml').read_text()
    for old, new in (('depth_edge_rel: 0.05', 'depth_edge_rel: -1'),
                     ('max_anisotropy: 8.0', 'max_anisotropy: 0.5'),
                     ('seed_mask_alpha: 0.5', 'seed_mask_alpha: null')):
        assert old in base
        f = tmp_path / 'c.yaml'
        f.write_text(base.replace(old, new))
        with pytest.raises(ConfigError):
            load_config(f)


def test_quality_settings_are_on_where_intended():
    on = load_config(CONFIG_DIR / 'onboard.yaml')
    assert on.model.init.seed_mask_alpha and on.model.prune_opacity and on.model.max_anisotropy
    assert on.keyframes.min_laplacian_var == load_config(CONFIG_DIR / 'offline.yaml').keyframes.min_laplacian_var
    assert on.strategy.params['cap_max'] < on.model.max_gaussians       # headroom for new seeds


def test_viewer_cameras_roundtrip(tmp_path):
    pytest.importorskip('cv2')
    from gs_explore.online.live import write_cameras
    from gs_explore.viewer import load_cameras, matrix_to_quat_wxyz, quat_wxyz_to_matrix

    cfg = _offline_cfg()
    vs = _views(cfg, 3)
    write_cameras(vs, tmp_path / 'cameras.json')
    cams = load_cameras(tmp_path / 'map_final.ply')
    assert len(cams) == 3 and np.allclose(cams[1]['T'], vs[1].T_np)
    fy = vs[0].K_np[1, 1]
    assert cams[0]['fov_y'] == pytest.approx(2 * math.atan(0.5 * vs[0].height / fy))
    assert load_cameras(tmp_path / 'nothing' / 'x.ply') == []
    for R in (np.eye(3), R_LINK_FROM_OPTICAL, vs[2].T_np[:3, :3],
              np.diag([1.0, -1.0, -1.0]), np.diag([-1.0, 1.0, -1.0])):
        assert np.allclose(quat_wxyz_to_matrix(matrix_to_quat_wxyz(R)), R, atol=1e-9)
    assert json.loads((tmp_path / 'cameras.json').read_text())[0]['width'] == vs[0].width
