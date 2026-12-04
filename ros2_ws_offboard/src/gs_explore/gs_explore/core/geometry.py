"""Rigid-body helpers (numpy). Quaternions are (x, y, z, w), as in ROS and TUM files.

Poses are 4x4 homogeneous matrices named T_a_b: they map points from frame b into
frame a (p_a = T_a_b @ p_b). The camera convention is ROS/OpenCV optical (x right,
y down, z forward), which is also what gsplat's viewmats expect.
"""

from __future__ import annotations

from pathlib import Path
from typing import Tuple

import numpy as np


def quat_normalize(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64)
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def quat_to_rotmat(q: np.ndarray) -> np.ndarray:
    """(..., 4) xyzw -> (..., 3, 3)."""
    x, y, z, w = np.moveaxis(quat_normalize(q), -1, 0)
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
        np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
        np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1),
    ], -2)


def rotmat_to_quat(R: np.ndarray) -> np.ndarray:
    """(3, 3) -> (4,) xyzw with w >= 0 (Shepperd's method)."""
    R = np.asarray(R, dtype=np.float64)
    tr = np.trace(R)
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s]
    q = quat_normalize(np.array(q))
    return -q if q[3] < 0 else q


def quat_slerp(q0: np.ndarray, q1: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Spherical interpolation, vectorized over the leading axis; t in [0, 1]."""
    q0, q1 = quat_normalize(q0), quat_normalize(q1)
    t = np.asarray(t, dtype=np.float64)[..., None]
    dot = np.sum(q0 * q1, axis=-1, keepdims=True)
    q1 = np.where(dot < 0, -q1, q1)               # shortest path
    dot = np.abs(dot)
    near = dot > 0.9995
    theta = np.arccos(np.clip(dot, -1.0, 1.0))
    sin_theta = np.where(near, 1.0, np.sin(theta))
    w0 = np.where(near, 1.0 - t, np.sin((1.0 - t) * theta) / sin_theta)
    w1 = np.where(near, t, np.sin(t * theta) / sin_theta)
    return quat_normalize(w0 * q0 + w1 * q1)


def make_pose(t: np.ndarray, q: np.ndarray) -> np.ndarray:
    """(..., 3), (..., 4) -> (..., 4, 4)."""
    t = np.asarray(t, dtype=np.float64)
    T = np.zeros(t.shape[:-1] + (4, 4))
    T[..., :3, :3] = quat_to_rotmat(q)
    T[..., :3, 3] = t
    T[..., 3, 3] = 1.0
    return T


def invert_pose(T: np.ndarray) -> np.ndarray:
    T = np.asarray(T, dtype=np.float64)
    R = T[..., :3, :3]
    Rt = np.swapaxes(R, -1, -2)
    out = np.zeros_like(T)
    out[..., :3, :3] = Rt
    out[..., :3, 3] = -np.einsum('...ij,...j->...i', Rt, T[..., :3, 3])
    out[..., 3, 3] = 1.0
    return out


def transform_points(T: np.ndarray, pts: np.ndarray) -> np.ndarray:
    """Apply a 4x4 pose to (N, 3) points."""
    return pts @ T[:3, :3].T + T[:3, 3]


def rotation_angle(R: np.ndarray) -> float:
    """Angle (rad) of a rotation matrix."""
    c = (np.trace(R) - 1.0) / 2.0
    return float(np.arccos(np.clip(c, -1.0, 1.0)))


def yaw_from_rotmat(R: np.ndarray) -> float:
    """Heading of the body x axis in the world xy plane (REP-103 body frame)."""
    return float(np.arctan2(R[1, 0], R[0, 0]))


def planar_pose(x: float, y: float, z: float, yaw: float) -> np.ndarray:
    c, s = np.cos(yaw), np.sin(yaw)
    T = np.eye(4)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:3, 3] = [x, y, z]
    return T


def interpolate_poses(stamps_ns: np.ndarray, t: np.ndarray, q: np.ndarray,
                      query_ns: np.ndarray, max_gap_ns: int) -> Tuple[np.ndarray, np.ndarray]:
    """Interpolate a trajectory at query stamps.

    Translation is linear, rotation is SLERP. A query is valid only if it lies inside the
    trajectory's time span and both bracketing samples are within max_gap_ns of it.

    Returns (poses (M, 4, 4), valid (M,) bool). Invalid rows are identity.
    """
    stamps_ns = np.asarray(stamps_ns, dtype=np.int64)
    query_ns = np.asarray(query_ns, dtype=np.int64)
    if stamps_ns.ndim != 1 or len(stamps_ns) < 2:
        raise ValueError('need at least two trajectory samples')
    if np.any(np.diff(stamps_ns) <= 0):
        raise ValueError('trajectory stamps must be strictly increasing')
    # lo/hi bracket the query: stamps[lo] <= query <= stamps[hi].
    hi = np.clip(np.searchsorted(stamps_ns, query_ns, side='right'), 1, len(stamps_ns) - 1)
    lo = hi - 1
    in_span = (query_ns >= stamps_ns[0]) & (query_ns <= stamps_ns[-1])
    d_lo = query_ns - stamps_ns[lo]
    d_hi = stamps_ns[hi] - query_ns
    exact = (d_lo == 0) | (d_hi == 0)
    valid = in_span & (((d_lo <= max_gap_ns) & (d_hi <= max_gap_ns)) | exact)
    dt = (stamps_ns[hi] - stamps_ns[lo]).astype(np.float64)
    alpha = np.clip((query_ns - stamps_ns[lo]) / dt, 0.0, 1.0)
    tt = t[lo] + alpha[:, None] * (t[hi] - t[lo])
    qq = quat_slerp(q[lo], q[hi], alpha)
    poses = make_pose(tt, qq)
    poses[~valid] = np.eye(4)
    return poses, valid


def read_tum(path: Path) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """TUM trajectory 'stamp x y z qx qy qz qw' (stamp in seconds) -> (ns, t, q)."""
    rows = []
    for line in Path(path).read_text().splitlines():
        line = line.strip()
        if not line or line.startswith('#'):
            continue
        parts = line.split()
        if len(parts) != 8:
            raise ValueError(f'{path}: expected 8 columns, got {len(parts)}: {line!r}')
        rows.append(parts)
    if not rows:
        raise ValueError(f'{path}: empty trajectory')
    # Parse the stamp from text so nanoseconds survive (float64 seconds loses them).
    ns = np.array([_seconds_text_to_ns(r[0]) for r in rows], dtype=np.int64)
    vals = np.array([[float(v) for v in r[1:]] for r in rows], dtype=np.float64)
    order = np.argsort(ns, kind='stable')
    ns, vals = ns[order], vals[order]
    keep = np.concatenate([[True], np.diff(ns) > 0])          # drop duplicate stamps
    return ns[keep], vals[keep, :3], vals[keep, 3:]


def write_tum(path: Path, stamps_ns: np.ndarray, t: np.ndarray, q: np.ndarray) -> None:
    lines = [f'{s // 1_000_000_000}.{s % 1_000_000_000:09d} '
             + ' '.join(f'{v:.9f}' for v in (*tt, *qq))
             for s, tt, qq in zip(np.asarray(stamps_ns, dtype=np.int64), t, q)]
    Path(path).write_text('\n'.join(lines) + '\n')


def _seconds_text_to_ns(text: str) -> int:
    if 'e' in text.lower():
        return int(round(float(text) * 1e9))
    sign = -1 if text.startswith('-') else 1
    text = text.lstrip('+-')
    whole, _, frac = text.partition('.')
    frac = (frac + '000000000')[:9]
    return sign * (int(whole or 0) * 1_000_000_000 + int(frac))


def backproject_depth(depth_m: np.ndarray, K: np.ndarray, T_world_cam: np.ndarray, stride: int,
                      depth_min: float, depth_max: float):
    """World points of every stride-th pixel with depth in (depth_min, depth_max).
    Returns (points (M, 3), pixel rows v, pixel cols u, depth z)."""
    h, w = depth_m.shape
    v, u = np.mgrid[stride // 2:h:stride, stride // 2:w:stride]
    z = depth_m[v, u]
    ok = (z > depth_min) & (z < depth_max)
    u, v, z = u[ok], v[ok], z[ok]
    x = (u - K[0, 2]) / K[0, 0] * z
    y = (v - K[1, 2]) / K[1, 1] * z
    pts = np.stack([x, y, z], 1) @ T_world_cam[:3, :3].T + T_world_cam[:3, 3]
    return pts, v, u, z


def drop_depth_edges(depth_m: np.ndarray, rel: float) -> np.ndarray:
    """Copy of depth with pixels at depth discontinuities set to 0 (invalid): where the
    3x3 neighborhood's valid depths span more than rel x the pixel's depth. Stereo depth
    puts "flying pixels" there, between a foreground edge and the background."""
    d = np.asarray(depth_m, dtype=np.float32)
    valid = d > 0
    pad_hi = np.pad(np.where(valid, d, -np.inf), 1, mode='edge')
    pad_lo = np.pad(np.where(valid, d, np.inf), 1, mode='edge')
    win_hi = np.lib.stride_tricks.sliding_window_view(pad_hi, (3, 3)).max(axis=(2, 3))
    win_lo = np.lib.stride_tricks.sliding_window_view(pad_lo, (3, 3)).min(axis=(2, 3))
    edge = valid & ((win_hi - win_lo) > rel * d)
    out = d.copy()
    out[edge] = 0.0
    return out


def path_length(t: np.ndarray) -> float:
    """Summed translation along an (N, 3) trajectory."""
    if len(t) < 2:
        return 0.0
    return float(np.linalg.norm(np.diff(t, axis=0), axis=1).sum())
