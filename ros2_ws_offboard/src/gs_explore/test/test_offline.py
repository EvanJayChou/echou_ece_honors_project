"""export (synthetic rover bag) and align (ICP)."""

import numpy as np
import pytest

from conftest import CONFIG_DIR, T_base_cam, T_base_lidar, small_intrinsics
from gs_explore.core.config import load_config
from gs_explore.core.geometry import (interpolate_poses, invert_pose, planar_pose, read_tum,
                                      transform_points)
from gs_explore.core.runpkg import RunPackage
from gs_explore.offline import bagio
from gs_explore.offline.align import AlignmentError, align_run, icp_point_to_plane
from gs_explore.offline.export import export_run
from rover_bag import T0_NS, base_pose, room_points, write_bag, write_glim_dump


@pytest.fixture
def cfg():
    return load_config(CONFIG_DIR / 'offline.yaml')


def _export(tmp_path, cfg, run_id='run1', arm='nbv', **bag_kw):
    intr = small_intrinsics()
    info = write_bag(tmp_path / f'{run_id}_bag', intr, **bag_kw)
    write_glim_dump(tmp_path / f'{run_id}_glim')
    out = export_run(cfg, tmp_path / f'{run_id}_bag', tmp_path / f'{run_id}_glim',
                     tmp_path / 'runs', run_id, arm, 's1')
    return RunPackage(out), info, intr


def test_export_poses_window_and_manifest(tmp_path, cfg):
    pkg, info, intr = _export(tmp_path, cfg)
    stamps = np.array(info['image_stamps'])
    in_window = stamps[(stamps >= T0_NS + 0.5e9) & (stamps <= T0_NS + 3.5e9)]
    assert pkg.stamps_ns().tolist() == in_window.tolist()
    assert pkg.manifest['exploration_window'] == 'mission'
    assert pkg.manifest['arm'] == 'nbv' and len(pkg.manifest['bag_sha256']) == 64

    # T_world_cam must equal GLIM's interpolated lidar pose composed with T_lidar_cam
    tr_ns, tr_t, tr_q = read_tum(tmp_path / 'run1_glim' / 'traj_lidar.txt')
    T_lidar_cam = invert_pose(T_base_lidar()) @ T_base_cam()
    expect, ok = interpolate_poses(tr_ns, tr_t, tr_q, pkg.stamps_ns(), int(0.15e9))
    assert ok.all()
    for f, Tl in zip(pkg.frames, expect):
        assert np.allclose(f.T_world_cam, Tl @ T_lidar_cam, atol=1e-6)
        # ... and be close to the true camera pose (interpolation error only)
        truth = base_pose((f.stamp_ns - T0_NS) / 1e9) @ T_base_cam()
        assert np.linalg.norm(f.T_world_cam[:3, 3] - truth[:3, 3]) < 5e-3
    assert np.allclose(pkg.T_lidar_cam, T_lidar_cam, atol=1e-9)
    assert np.allclose(pkg.T_base_cam, T_base_cam(), atol=1e-9)
    assert (pkg.intrinsics.width, pkg.intrinsics.height) == (intr.width, intr.height)

    # depth survives in millimeters; the map lies on the room walls
    d = pkg.load_depth_m(0)
    assert d.max() > 0.5 and d.dtype == np.float32
    m = pkg.map_points()
    assert len(m) > 100
    assert np.abs(m).max() < 2.6


def test_export_whole_bag_without_mission(tmp_path, cfg):
    pkg, info, _ = _export(tmp_path, cfg, run_id='tele', arm='teleop', mission=None)
    assert pkg.manifest['exploration_window'] == 'whole bag'
    # GLIM trajectory covers [0, 4] s, so every image gets a pose
    assert len(pkg.frames) == len(info['image_stamps'])


def test_export_rejects_distorted_camera(tmp_path, cfg):
    with pytest.raises(bagio.BagError, match='distortion'):
        _export(tmp_path, cfg, run_id='dist', distortion=True)
    assert not (tmp_path / 'runs' / 'dist').exists()
    assert not (tmp_path / 'runs' / 'dist.tmp').exists()


def test_static_tf_lookup():
    T_ab = planar_pose(1, 0, 0, 0.3)
    T_bc = planar_pose(0, 2, 0, -0.1)
    tf = bagio.StaticTf({('a', 'b'): T_ab, ('b', 'c'): T_bc})
    assert np.allclose(tf.lookup('a', 'c'), T_ab @ T_bc)
    assert np.allclose(tf.lookup('c', 'a'), invert_pose(T_ab @ T_bc))
    with pytest.raises(bagio.BagError):
        tf.lookup('a', 'zzz')


def test_icp_recovers_offset(cfg):
    target = room_points(20000, seed=1)
    T_true = planar_pose(0.08, -0.05, 0.02, 0.04)        # small start-pose difference
    source = transform_points(invert_pose(T_true), target)
    res = icp_point_to_plane(source, target, cfg.align)
    assert res.fitness > 0.9 and res.rmse < 0.01
    assert np.allclose(res.T_target_source, T_true, atol=5e-3)


def test_align_run_writes_alignment_and_fails_loudly(tmp_path, cfg):
    a, _, _ = _export(tmp_path, cfg, run_id='a')
    b, _, _ = _export(tmp_path, cfg, run_id='b')
    res = align_run(a, b, cfg.align)
    assert res.fitness > 0.9
    assert np.allclose(a.load_alignment()['T_ref_run'], np.eye(4), atol=1e-2)
    cfg.align.min_fitness = 1.01           # unreachable: must fail loudly, not pass quietly
    with pytest.raises(AlignmentError, match='fitness'):
        align_run(a, b, cfg.align)
