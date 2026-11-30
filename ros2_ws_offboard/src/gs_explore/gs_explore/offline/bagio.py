"""Reading rover bags without ROS (the `rosbags` library, Apache-2.0).

Works on any machine: the lab laptop, the Jetson container or an NRP pod. Message
definitions come from the bag itself, falling back to the stock Jazzy type store.
"""

from __future__ import annotations

from collections import deque
from pathlib import Path
from typing import Dict, Iterator, List, Optional, Tuple

import numpy as np

from gs_explore.core.geometry import invert_pose, make_pose
from gs_explore.core.runpkg import Intrinsics


class BagError(RuntimeError):
    pass


def open_bag(path: Path):
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore

    reader = AnyReader([Path(path)], default_typestore=get_typestore(Stores.ROS2_JAZZY))
    reader.open()
    return reader


def stamp_ns(header) -> int:
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


def _connections(reader, topic: str):
    conns = [c for c in reader.connections if c.topic == topic]
    if not conns:
        raise BagError(f'topic {topic} not in bag (has: {sorted({c.topic for c in reader.connections})})')
    return conns


def has_topic(reader, topic: str) -> bool:
    return any(c.topic == topic for c in reader.connections)


def iter_messages(reader, topic: str):
    for conn, t, raw in reader.messages(connections=_connections(reader, topic)):
        yield t, reader.deserialize(raw, conn.msgtype)


# ── TF ─────────────────────────────────────────────────────────────────────────

class StaticTf:
    """The /tf_static tree of a bag; resolves T_parent_child between any two frames."""

    def __init__(self, edges: Dict[Tuple[str, str], np.ndarray]):
        self.edges = edges                       # (parent, child) -> T_parent_child
        self.adj: Dict[str, List[Tuple[str, np.ndarray]]] = {}
        for (p, c), T in edges.items():
            self.adj.setdefault(p, []).append((c, T))
            self.adj.setdefault(c, []).append((p, invert_pose(T)))

    @classmethod
    def from_bag(cls, reader, topic: str = '/tf_static') -> 'StaticTf':
        edges = {}
        for _, msg in iter_messages(reader, topic):
            for tf in msg.transforms:
                tr, q = tf.transform.translation, tf.transform.rotation
                edges[(tf.header.frame_id.lstrip('/'), tf.child_frame_id.lstrip('/'))] = make_pose(
                    np.array([tr.x, tr.y, tr.z]), np.array([q.x, q.y, q.z, q.w]))
        if not edges:
            raise BagError(f'{topic} has no transforms: start the robot stack before recording')
        return cls(edges)

    def lookup(self, target: str, source: str) -> np.ndarray:
        """T_target_source: maps points in `source` into `target` (BFS over the tree)."""
        if target == source:
            return np.eye(4)
        seen = {target}
        queue = deque([(target, np.eye(4))])
        while queue:
            frame, T = queue.popleft()
            for nxt, T_edge in self.adj.get(frame, []):
                if nxt in seen:
                    continue
                T_next = T @ T_edge
                if nxt == source:
                    return T_next
                seen.add(nxt)
                queue.append((nxt, T_next))
        raise BagError(f'no static transform between {target!r} and {source!r} '
                       f'(frames: {sorted(self.adj)})')


# ── camera ─────────────────────────────────────────────────────────────────────

def read_camera_info(reader, topic: str) -> Tuple[Intrinsics, str]:
    for _, msg in iter_messages(reader, topic):
        d = np.asarray(msg.d, dtype=np.float64)
        if d.size and np.any(np.abs(d) > 1e-9):
            raise BagError(f'{topic} reports non-zero distortion {d.tolist()}: run the OAK-D '
                           'with rgb_undistort:=true (the mapper assumes pinhole images)')
        k = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
        return (Intrinsics(int(msg.width), int(msg.height), k[0, 0], k[1, 1], k[0, 2], k[1, 2]),
                msg.header.frame_id.lstrip('/'))
    raise BagError(f'{topic} has no messages')


def decode_image(msg) -> np.ndarray:
    """sensor_msgs/Image -> numpy: bgr8/rgb8 -> (H, W, 3) BGR uint8; 16UC1/mono16 -> uint16."""
    h, w, step = int(msg.height), int(msg.width), int(msg.step)
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    enc = msg.encoding
    if enc in ('bgr8', 'rgb8'):
        img = buf.reshape(h, step)[:, :w * 3].reshape(h, w, 3)
        return img[:, :, ::-1].copy() if enc == 'rgb8' else img.copy()
    if enc in ('16UC1', 'mono16'):
        dt = np.dtype('>u2' if msg.is_bigendian else '<u2')
        rows = buf.reshape(h, step)[:, :w * 2].copy()
        return rows.view(dt).reshape(h, w).astype(np.uint16)
    raise BagError(f'unsupported image encoding {enc!r}')


def iter_rgbd(reader, color_topic: str, depth_topic: str,
              start_ns: Optional[int] = None, end_ns: Optional[int] = None
              ) -> Iterator[Tuple[int, np.ndarray, np.ndarray]]:
    """Yield (stamp_ns, bgr, depth_u16) for color/depth pairs with identical header stamps.

    oakd_publisher stamps both images of a registered pair with the same capture time,
    so exact matching is correct; unmatched frames are dropped.
    """
    conns = _connections(reader, color_topic) + _connections(reader, depth_topic)
    pending: Dict[str, Dict[int, np.ndarray]] = {color_topic: {}, depth_topic: {}}
    for conn, _, raw in reader.messages(connections=conns):
        msg = reader.deserialize(raw, conn.msgtype)
        s = stamp_ns(msg.header)
        if (start_ns is not None and s < start_ns) or (end_ns is not None and s > end_ns):
            continue
        other = depth_topic if conn.topic == color_topic else color_topic
        if s in pending[other]:
            mate = pending[other].pop(s)
            img = decode_image(msg)
            bgr, depth = (img, mate) if conn.topic == color_topic else (mate, img)
            yield s, bgr, depth
            # anything older than this pair will never be matched
            for d in pending.values():
                for k in [k for k in d if k < s]:
                    del d[k]
        else:
            pending[conn.topic][s] = decode_image(msg)


# ── mission window ─────────────────────────────────────────────────────────────

def mission_window(reader, topic: str) -> Tuple[Optional[int], Optional[int]]:
    """(start_ns, end_ns) from 'start'/'end' on /mission/control (bag receive time).
    The first start and the first end after it; either may be None."""
    if not has_topic(reader, topic):
        return None, None
    start = end = None
    for t, msg in iter_messages(reader, topic):
        cmd = str(msg.data).strip().lower()
        if cmd == 'start' and start is None:
            start = t
        elif cmd == 'end' and start is not None and end is None:
            end = t
    return start, end


# ── LiDAR ──────────────────────────────────────────────────────────────────────

_PF = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}


def pointcloud_xyz(msg) -> np.ndarray:
    """sensor_msgs/PointCloud2 -> (N, 3) float64, finite points only."""
    fields = {f.name: f for f in msg.fields}
    for k in ('x', 'y', 'z'):
        if k not in fields:
            raise BagError(f'PointCloud2 has no {k!r} field')
    end = '>' if msg.is_bigendian else '<'
    dtype = np.dtype({'names': ['x', 'y', 'z'],
                      'formats': [end + _PF[fields[k].datatype] for k in ('x', 'y', 'z')],
                      'offsets': [fields[k].offset for k in ('x', 'y', 'z')],
                      'itemsize': int(msg.point_step)})
    n = int(msg.width) * int(msg.height)
    arr = np.frombuffer(np.asarray(msg.data, dtype=np.uint8).tobytes(), dtype=dtype, count=n)
    pts = np.stack([arr['x'], arr['y'], arr['z']], 1).astype(np.float64)
    return pts[np.all(np.isfinite(pts), axis=1)]
