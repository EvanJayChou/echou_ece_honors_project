"""Sensor bag + GLIM dump -> run package (design §6.1).

Poses: GLIM's optimized lidar trajectory (traj_lidar.txt, TUM) is interpolated at each
image's capture stamp and composed with T_lidar_cam from the bag's /tf_static:

    T_world_cam(t) = T_world_lidar(t) @ T_lidar_cam

Both clocks are the host clock: oakd_publisher stamps images with the device capture
time shifted onto the ROS clock, and livox_ros_driver2 (without PTP) stamps packets with
the host clock on arrival.

Run GLIM first (on the Jetson's container or any machine with GLIM):
    ros2 run glim_ros glim_rosbag <bag> --ros-args -p config_path:=<cfg> \
        -p dump_path:=<dump> -p auto_quit:=true
"""

from __future__ import annotations

import hashlib
import logging
import os
import subprocess
from pathlib import Path
from typing import Optional

import numpy as np

from gs_explore import __version__
from gs_explore.core.config import Config
from gs_explore.core.geometry import interpolate_poses, read_tum, transform_points, write_tum
from gs_explore.core.runpkg import ARMS, RunPackageWriter, voxel_downsample
from gs_explore.offline import bagio

log = logging.getLogger(__name__)


def _sha256_tree(path: Path) -> str:
    """Hash a file, or every file under a directory (sorted relative paths + contents)."""
    path = Path(path)
    h = hashlib.sha256()
    files = [path] if path.is_file() else sorted(p for p in path.rglob('*') if p.is_file())
    for f in files:
        h.update(str(f.relative_to(path) if path.is_dir() else f.name).encode())
        with open(f, 'rb') as fh:
            for chunk in iter(lambda: fh.read(1 << 22), b''):
                h.update(chunk)
    return h.hexdigest()


def _git_sha() -> Optional[str]:
    if os.environ.get('GS_EXPLORE_GIT_SHA'):
        return os.environ['GS_EXPLORE_GIT_SHA']
    try:
        out = subprocess.run(['git', 'rev-parse', 'HEAD'], cwd=Path(__file__).parent,
                             capture_output=True, text=True, timeout=5)
        return out.stdout.strip() or None
    except (OSError, subprocess.SubprocessError):
        return None


def export_run(cfg: Config, bag: Path, glim_dump: Path, runs_root: Path, run_id: str,
               arm: str, session_id: str, start_ns: Optional[int] = None,
               end_ns: Optional[int] = None) -> Path:
    if arm not in ARMS:
        raise ValueError(f'arm must be one of {ARMS}')
    e = cfg.export
    traj_path = Path(glim_dump) / 'traj_lidar.txt'
    if not traj_path.is_file():
        raise FileNotFoundError(f'{traj_path} missing: run glim_rosbag on the bag first')
    tr_ns, tr_t, tr_q = read_tum(traj_path)

    reader = bagio.open_bag(bag)
    writer = None
    try:
        tf = bagio.StaticTf.from_bag(reader)
        intr, cam_frame = bagio.read_camera_info(reader, e.camera_info_topic)
        T_lidar_cam = tf.lookup(e.lidar_frame, cam_frame)
        T_base_cam = tf.lookup(e.base_frame, cam_frame)

        m_start, m_end = bagio.mission_window(reader, e.mission_topic)
        start_ns = start_ns if start_ns is not None else m_start
        end_ns = end_ns if end_ns is not None else m_end
        window = 'mission' if m_start is not None else 'whole bag'
        log.info('exploration window: %s (%s .. %s)', window, start_ns, end_ns)

        writer = RunPackageWriter(runs_root, run_id, e.rgb_format)
        max_gap = int(e.max_pose_gap_s * 1e9)
        n_seen = n_no_pose = 0
        first_ns = last_ns = None
        for s, bgr, depth in bagio.iter_rgbd(reader, e.color_topic, e.depth_topic, start_ns, end_ns):
            n_seen += 1
            if bgr.shape[:2] != (intr.height, intr.width) or depth.shape != (intr.height, intr.width):
                raise bagio.BagError(f'image size {bgr.shape[:2]}/{depth.shape} != camera_info '
                                     f'{intr.height}x{intr.width}: depth must be aligned to color')
            T_world_lidar, ok = interpolate_poses(tr_ns, tr_t, tr_q, np.array([s]), max_gap)
            if not ok[0]:
                n_no_pose += 1
                continue
            writer.add_frame(s, bgr, depth, T_world_lidar[0] @ T_lidar_cam)
            first_ns = s if first_ns is None else first_ns
            last_ns = s
        log.info('frames: %d paired, %d without a GLIM pose, %d exported',
                 n_seen, n_no_pose, writer.num_frames)
        if writer.num_frames == 0:
            raise bagio.BagError('no frames exported (no color/depth pairs with GLIM poses)')

        # Trajectory restricted to the window (path length), and a LiDAR map.
        lo = start_ns if start_ns is not None else first_ns
        hi = end_ns if end_ns is not None else last_ns
        sel = (tr_ns >= lo) & (tr_ns <= hi)
        tmp_traj = writer.tmp / 'trajectory.txt'
        write_tum(tmp_traj, tr_ns[sel], tr_t[sel], tr_q[sel])
        writer.write_points('map.ply', _lidar_map(reader, cfg, tr_ns, tr_t, tr_q, lo, hi))
        n_decisions = _decisions(reader, e.decision_topic, writer.tmp / 'decisions.jsonl')

        manifest = {
            'arm': arm,
            'session_id': session_id,
            'exploration_start_ns': int(lo),
            'exploration_end_ns': int(hi),
            'exploration_window': window,
            'depth_scale': cfg.camera.depth_scale,
            'camera_frame': cam_frame,
            'bag': str(Path(bag).name),
            'bag_sha256': _sha256_tree(bag),
            'glim_dump_sha256': _sha256_tree(traj_path),
            'glim_config_sha256': (_sha256_tree(Path(glim_dump) / 'config')
                                   if (Path(glim_dump) / 'config').is_dir() else None),
            'exporter_version': __version__,
            'exporter_git_sha': _git_sha(),
            'export_config_sha256': cfg.sha256,
            'frames_paired': n_seen,
            'frames_without_pose': n_no_pose,
            'decisions': n_decisions,
        }
        return writer.finalize(manifest, intr, T_base_cam, T_lidar_cam)
    except BaseException:
        if writer is not None:
            writer.abort()
        raise
    finally:
        reader.close()


def _decisions(reader, topic: str, path: Path) -> int:
    """Copy the onboard planner's per-cycle Decisions (JSON strings) out of the bag.
    Their poses are in the live GLIM frame, which starts where the offline re-run does."""
    if not bagio.has_topic(reader, topic):
        return 0
    n = 0
    with open(path, 'w') as fh:
        for _, msg in bagio.iter_messages(reader, topic):
            fh.write(str(msg.data).strip() + '\n')
            n += 1
    return n


def _lidar_map(reader, cfg: Config, tr_ns, tr_t, tr_q, lo: int, hi: int) -> np.ndarray:
    """Every n-th scan inside the window, posed by GLIM, voxel-downsampled. Not deskewed:
    at rover speeds the smear is well under the 5 cm voxels used for alignment/coverage."""
    e = cfg.export
    chunks, n = [], 0
    for _, msg in bagio.iter_messages(reader, e.lidar_topic):
        s = bagio.stamp_ns(msg.header)
        if s < lo or s > hi:
            continue
        n += 1
        if (n - 1) % e.map_every_n_scans:
            continue
        T, ok = interpolate_poses(tr_ns, tr_t, tr_q, np.array([s]), int(e.max_pose_gap_s * 1e9))
        if not ok[0]:
            continue
        pts = bagio.pointcloud_xyz(msg)
        r = np.linalg.norm(pts, axis=1)
        pts = pts[(r > e.lidar_min_range_m) & (r < e.lidar_max_range_m)]
        chunks.append(voxel_downsample(transform_points(T[0], pts), e.map_voxel_m))
        if len(chunks) >= 50:                         # keep memory bounded
            chunks = [voxel_downsample(np.concatenate(chunks), e.map_voxel_m)]
    if not chunks:
        raise bagio.BagError(f'no {e.lidar_topic} scans with GLIM poses in the window')
    return voxel_downsample(np.concatenate(chunks), e.map_voxel_m)
