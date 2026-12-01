"""Synthetic rover bag + GLIM dump with the real topic layout, for export tests."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from conftest import ROOM, T_base_cam, T_base_lidar, render_room
from gs_explore.core.geometry import invert_pose, planar_pose, rotmat_to_quat, write_tum

T0_NS = 1_700_000_000 * 1_000_000_000
DURATION_S = 4.0
CAM_FRAME = 'oakd_camera_optical_frame'


def base_pose(t_s: float) -> np.ndarray:
    a = 2 * math.pi * t_s / 8.0                    # half a lap over the bag
    return planar_pose(0.8 * math.cos(a), 0.6 * math.sin(a), 0.0, a + math.pi / 2)


def lidar_pose(t_s: float) -> np.ndarray:
    return base_pose(t_s) @ T_base_lidar()


def room_points(n: int = 4000, seed: int = 0) -> np.ndarray:
    rng = np.random.default_rng(seed)
    pts = rng.uniform(ROOM[0], ROOM[1], (n, 3))
    axis = rng.integers(0, 3, n)
    side = rng.integers(0, 2, n)
    pts[np.arange(n), axis] = ROOM[side, axis]
    return pts


def write_glim_dump(dump: Path, hz: float = 10.0) -> None:
    dump.mkdir(parents=True, exist_ok=True)
    ts = np.arange(0.0, DURATION_S + 1e-9, 1.0 / hz)
    poses = [lidar_pose(t) for t in ts]
    write_tum(dump / 'traj_lidar.txt', (T0_NS + (ts * 1e9).round()).astype(np.int64),
              np.array([p[:3, 3] for p in poses]),
              np.array([rotmat_to_quat(p[:3, :3]) for p in poses]))
    (dump / 'config').mkdir(exist_ok=True)
    (dump / 'config' / 'config.json').write_text('{"synthetic": true}')


def write_bag(path: Path, intr, distortion: bool = False, mission=(0.5, 3.5),
              image_hz: float = 5.0, decisions=()) -> dict:
    """decisions: [(t_s, json_text)] published on /gs_explore/cycle."""
    from rosbags.rosbag2 import StoragePlugin, Writer
    from rosbags.typesys import Stores, get_typestore

    ts = get_typestore(Stores.ROS2_JAZZY)
    T = ts.types
    Time, Header = T['builtin_interfaces/msg/Time'], T['std_msgs/msg/Header']

    def hdr(ns, frame):
        return Header(stamp=Time(sec=int(ns // 1_000_000_000), nanosec=int(ns % 1_000_000_000)),
                      frame_id=frame)

    def tfs(parent, child, M, ns):
        q = rotmat_to_quat(M[:3, :3])
        return T['geometry_msgs/msg/TransformStamped'](
            header=hdr(ns, parent), child_frame_id=child,
            transform=T['geometry_msgs/msg/Transform'](
                translation=T['geometry_msgs/msg/Vector3'](x=M[0, 3], y=M[1, 3], z=M[2, 3]),
                rotation=T['geometry_msgs/msg/Quaternion'](x=q[0], y=q[1], z=q[2], w=q[3])))

    w = Writer(path, version=9, storage_plugin=StoragePlugin.MCAP)
    w.open()
    conns = {}

    def put(topic, msg, ns):
        if topic not in conns:
            conns[topic] = w.add_connection(topic, msg.__msgtype__, typestore=ts)
        w.write(conns[topic], int(ns), ts.serialize_cdr(msg, msg.__msgtype__))

    oakd_link = np.eye(4)
    oakd_link[:3, 3] = T_base_cam()[:3, 3]
    optical = invert_pose(oakd_link) @ T_base_cam()
    put('/tf_static', T['tf2_msgs/msg/TFMessage'](transforms=[
        tfs('base_link', 'livox_frame', T_base_lidar(), T0_NS),
        tfs('base_link', 'oakd_link', oakd_link, T0_NS),
        tfs('oakd_link', CAM_FRAME, optical, T0_NS)]), T0_NS)

    K = intr.K()
    d = np.array([0.1, 0, 0, 0, 0.0]) if distortion else np.zeros(5)
    info = T['sensor_msgs/msg/CameraInfo'](
        header=hdr(T0_NS, CAM_FRAME), height=intr.height, width=intr.width,
        distortion_model='plumb_bob', d=d, k=K.flatten(), r=np.eye(3).flatten(),
        p=np.hstack([K, np.zeros((3, 1))]).flatten(), binning_x=0, binning_y=0,
        roi=T['sensor_msgs/msg/RegionOfInterest'](x_offset=0, y_offset=0, height=0, width=0,
                                                   do_rectify=False))

    PF = T['sensor_msgs/msg/PointField']
    fields = [PF(name=n, offset=4 * i, datatype=7, count=1) for i, n in enumerate('xyz')]
    walls = room_points()
    image_stamps = []
    events = []
    for k, t in enumerate(np.arange(0.0, DURATION_S, 0.1)):      # LiDAR 10 Hz
        events.append((t, 'lidar', None))
    for t in np.arange(0.03, DURATION_S, 1.0 / image_hz):         # images, offset from LiDAR
        events.append((t, 'image', None))
    if mission:
        events += [(mission[0], 'start', None), (mission[1], 'end', None)]
    events += [(t, 'decision', text) for t, text in decisions]
    for t, kind, payload in sorted(events, key=lambda e: e[0]):
        ns = T0_NS + int(round(t * 1e9))
        if kind == 'lidar':
            pts = (walls - lidar_pose(t)[:3, 3]) @ lidar_pose(t)[:3, :3]   # world -> lidar
            data = np.ascontiguousarray(pts, dtype='<f4').view(np.uint8).reshape(-1)
            put('/livox/lidar', T['sensor_msgs/msg/PointCloud2'](
                header=hdr(ns, 'livox_frame'), height=1, width=len(pts), fields=fields,
                is_bigendian=False, point_step=12, row_step=12 * len(pts), data=data,
                is_dense=True), ns)
        elif kind == 'image':
            Tc = base_pose(t) @ T_base_cam()
            rgb, depth = render_room(Tc, intr)
            bgr = np.ascontiguousarray(rgb[:, :, ::-1])
            d16 = (depth * 1000).round().astype('<u2')
            Img = T['sensor_msgs/msg/Image']
            put('/oakd/color/image_raw', Img(header=hdr(ns, CAM_FRAME), height=intr.height,
                width=intr.width, encoding='bgr8', is_bigendian=0, step=intr.width * 3,
                data=bgr.reshape(-1)), ns)
            put('/oakd/depth/image_raw', Img(header=hdr(ns, CAM_FRAME), height=intr.height,
                width=intr.width, encoding='16UC1', is_bigendian=0, step=intr.width * 2,
                data=d16.view(np.uint8).reshape(-1)), ns + 1000)
            info.header = hdr(ns, CAM_FRAME)
            put('/oakd/color/camera_info', info, ns)
            image_stamps.append(ns)
        elif kind == 'decision':
            put('/gs_explore/cycle', T['std_msgs/msg/String'](data=payload), ns)
        else:
            put('/mission/control', T['std_msgs/msg/String'](data=kind), ns)
    w.close()
    return {'image_stamps': image_stamps}
