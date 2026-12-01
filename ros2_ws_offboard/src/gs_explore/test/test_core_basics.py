"""Geometry, config, keyframe rule, occupancy grid, run package I/O."""

import math

import numpy as np
import pytest
import yaml

from conftest import CONFIG_DIR, ROOM, T_base_cam, scene_frames, small_intrinsics
from gs_explore.core import geometry as g
from gs_explore.core.config import ConfigError, load_config
from gs_explore.core.keyframes import (KeyframeSelector, evenly_subsample, laplacian_variance,
                                       select_keyframes)
from gs_explore.core.occupancy import FREE, OCCUPIED, OccupancyGrid, integrate_depth
from gs_explore.core.runpkg import (Intrinsics, RunPackage, RunPackageWriter, read_points_ply,
                                    voxel_downsample, write_points_ply)


# ── geometry ──
def test_quat_roundtrip_and_slerp():
    rng = np.random.default_rng(0)
    for _ in range(20):
        q = g.quat_normalize(rng.normal(size=4))
        q2 = g.rotmat_to_quat(g.quat_to_rotmat(q))
        assert np.allclose(np.abs(np.dot(q, q2)), 1.0, atol=1e-9)
    q0 = np.array([0, 0, 0, 1.0])
    q1 = g.rotmat_to_quat(g.planar_pose(0, 0, 0, math.pi / 2)[:3, :3])
    mid = g.quat_slerp(q0, q1, 0.5)
    assert math.isclose(g.yaw_from_rotmat(g.quat_to_rotmat(mid)), math.pi / 4, abs_tol=1e-9)


def test_invert_pose():
    T = g.planar_pose(1, 2, 3, 0.7)
    assert np.allclose(T @ g.invert_pose(T), np.eye(4))


def test_interpolate_poses_valid_and_gaps():
    ns = np.array([0, 100, 200, 1000], dtype=np.int64)
    t = np.array([[0, 0, 0], [1, 0, 0], [2, 0, 0], [3, 0, 0]], float)
    q = np.tile([0, 0, 0, 1.0], (4, 1))
    poses, ok = g.interpolate_poses(ns, t, q, np.array([50, 100, 200, 600, -5, 1001]), 150)
    assert ok.tolist() == [True, True, True, False, False, False]
    assert np.allclose(poses[0][:3, 3], [0.5, 0, 0])
    assert np.allclose(poses[1][:3, 3], [1, 0, 0])
    assert np.allclose(poses[3], np.eye(4))


def test_tum_roundtrip_keeps_nanoseconds(tmp_path):
    ns = np.array([1_700_000_000_123_456_789, 1_700_000_000_223_456_789], dtype=np.int64)
    t = np.array([[1.0, 2, 3], [4, 5, 6]])
    q = np.array([[0, 0, 0, 1.0], [0, 0, 0.7071067811865476, 0.7071067811865476]])
    g.write_tum(tmp_path / 't.txt', ns, t, q)
    ns2, t2, q2 = g.read_tum(tmp_path / 't.txt')
    assert ns2.tolist() == ns.tolist()
    assert np.allclose(t2, t) and np.allclose(q2, q)


# ── config ──
def test_shipped_configs_load():
    on = load_config(CONFIG_DIR / 'onboard.yaml', expect_mode='online')
    off = load_config(CONFIG_DIR / 'offline.yaml', expect_mode='offline')
    assert on.train.iters_per_cycle > 0 and off.train.iters > 0
    # the keyframe rule is shared by both modes
    assert (on.keyframes.min_translation_m, on.keyframes.min_rotation_rad) == \
        (off.keyframes.min_translation_m, off.keyframes.min_rotation_rad)
    assert len(off.sha256) == 64


def _write(tmp_path, data):
    p = tmp_path / 'c.yaml'
    p.write_text(yaml.safe_dump(data))
    return p


def _offline_dict():
    return yaml.safe_load((CONFIG_DIR / 'offline.yaml').read_text())


def test_config_rejects_unknown_and_bad_types(tmp_path):
    d = _offline_dict()
    d['train']['iterz'] = 5
    with pytest.raises(ConfigError, match='iterz'):
        load_config(_write(tmp_path, d))
    d = _offline_dict()
    d['train']['iters'] = 'many'
    with pytest.raises(ConfigError, match='integer'):
        load_config(_write(tmp_path, d))
    d = _offline_dict()
    del d['eval']
    with pytest.raises(ConfigError, match='eval'):
        load_config(_write(tmp_path, d))


def test_config_env_expansion(tmp_path, monkeypatch):
    d = _offline_dict()
    d['devices']['train'] = '${GS_TEST_DEVICE}'
    p = _write(tmp_path, d)
    with pytest.raises(ConfigError, match='GS_TEST_DEVICE'):
        load_config(p)
    monkeypatch.setenv('GS_TEST_DEVICE', 'cuda:1')
    assert load_config(p).devices.train == 'cuda:1'


def test_config_mode_check(tmp_path):
    with pytest.raises(ConfigError, match='expected mode'):
        load_config(CONFIG_DIR / 'onboard.yaml', expect_mode='offline')


# ── keyframes ──
def test_keyframe_rule():
    sel = KeyframeSelector(0.15, 0.2)
    poses = [g.planar_pose(x, 0, 0, 0) for x in (0, 0.05, 0.10, 0.16, 0.2, 0.32)]
    poses.append(g.planar_pose(0.32, 0, 0, 0.25))
    assert select_keyframes(np.stack(poses), sel) == [0, 3, 5, 6]


def test_keyframe_rule_skips_blurry_without_resetting():
    sel = KeyframeSelector(0.15, 0.2, min_laplacian_var=10.0)
    poses = np.stack([g.planar_pose(x, 0, 0, 0) for x in (0, 0.2, 0.21)])
    assert select_keyframes(poses, sel, [50.0, 1.0, 50.0]) == [0, 2]


def test_laplacian_variance_orders_sharpness():
    rng = np.random.default_rng(0)
    sharp = rng.integers(0, 255, (40, 40, 3)).astype(np.uint8)
    flat = np.full((40, 40, 3), 128, np.uint8)
    assert laplacian_variance(sharp) > 100 > laplacian_variance(flat)


def test_evenly_subsample():
    assert evenly_subsample(list(range(10)), 3) == [0, 4, 9]
    assert evenly_subsample([1, 2], 5) == [1, 2]


# ── occupancy ──
def test_grid_from_depth_marks_room():
    grid = OccupancyGrid(0.1, 8.0, (0.0, 0.0))
    intr = small_intrinsics(64, 48)
    for T, _, depth in scene_frames(16, intr):
        integrate_depth(grid, depth, intr.K(), T, base_z=0.0, band=(0.05, 0.6), stride=2,
                        depth_min=0.1, depth_max=10.0)
    st = grid.state()
    # camera 0 sits at (0.8, 0.15) looking along +y: free in front of it, wall at y = 1.5
    rc, _ = grid.world_to_cell(np.array([[0.95, 0.8], [0.95, ROOM[1, 1] + 0.05]]))
    assert st[rc[0, 0], rc[0, 1]] == FREE
    assert st[rc[1, 0], rc[1, 1]] == OCCUPIED
    trav = grid.traversable(0.3)
    dist = grid.path_distances((0.95, 0.5), trav)
    assert np.isfinite(dist[rc[0, 0], rc[0, 1]])
    assert not np.isfinite(dist[rc[1, 0], rc[1, 1]])


def test_path_distance_goes_around_wall():
    grid = OccupancyGrid(0.1, 4.0, (0.0, 0.0))
    grid.free[:] = 1
    grid.occ[5:35, 20] = 5                  # wall at x≈0 from y=-1.5 to 1.5
    trav = grid.traversable(0.0)
    dist = grid.path_distances((-1.0, 0.0), trav)
    rc, _ = grid.world_to_cell(np.array([[1.0, 0.0]]))
    straight = 2.0
    assert dist[rc[0, 0], rc[0, 1]] > straight + 1.0


# ── run package ──
def test_run_package_roundtrip(tmp_path):
    intr = small_intrinsics()
    w = RunPackageWriter(tmp_path, 'r1')
    frames = scene_frames(3, intr)
    for i, (T, rgb, depth) in enumerate(frames):
        w.add_frame(1000 + i, rgb[:, :, ::-1], (depth * 1000).astype(np.uint16), T)
    assert not (tmp_path / 'r1').exists()          # nothing final until finalize
    w.write_points('map.ply', np.random.default_rng(0).normal(size=(50, 3)))
    (w.tmp / 'trajectory.txt').write_text('')
    pkg_path = w.finalize({'arm': 'teleop', 'depth_scale': 0.001}, intr, T_base_cam(), np.eye(4))
    pkg = RunPackage(pkg_path)
    assert pkg.run_id == 'r1' and len(pkg.frames) == 3
    assert np.allclose(pkg.frames[1].T_world_cam, frames[1][0], atol=1e-7)
    assert np.array_equal(pkg.load_rgb(2), frames[2][1])
    assert np.allclose(pkg.load_depth_m(0), frames[0][2], atol=1e-3)
    assert np.allclose(pkg.T_base_cam, T_base_cam())
    with pytest.raises(FileExistsError):
        RunPackageWriter(tmp_path, 'r1')


def test_points_ply_and_voxels(tmp_path):
    pts = np.random.default_rng(1).uniform(-1, 1, (200, 3))
    write_points_ply(tmp_path / 'p.ply', pts)
    assert np.allclose(read_points_ply(tmp_path / 'p.ply'), pts, atol=1e-6)
    v = voxel_downsample(np.array([[0.01, 0.01, 0.01], [0.02, 0.02, 0.02], [0.5, 0.5, 0.5]]), 0.1)
    assert len(v) == 2


def test_intrinsics_scaled():
    i = Intrinsics(1280, 720, 1000, 1000, 639.5, 359.5).scaled(2)
    assert (i.width, i.height) == (640, 360)
    assert math.isclose(i.cx, 319.5) and math.isclose(i.fx, 500)
