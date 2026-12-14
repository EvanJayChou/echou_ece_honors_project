"""LiDAR depth for camera keyframes from the accumulated GLIM map (numpy only).

The run package's map.ply is GLIM's map in the same world frame as every frame's
T_world_cam (offline/export.py), so a keyframe's LiDAR depth is the map projected
through that pose. The map is a sparse voxel cloud, so each point is splatted as a
square of about its own width (point_size_m at its depth, capped at max_splat_px) and the
nearest point wins per pixel (z-buffer): without the footprint, far walls leak through
the gaps between the points of a near one.

Limits: the map is accumulated over the whole run, so anything that moved shows up in
every frame, and where the map has no points (outside the Mid-360's field of view, e.g.
the floor right next to the rover) the depth is 0 = invalid.
"""

from __future__ import annotations

from pathlib import Path
from typing import Optional

import numpy as np


def project_depth(points_world: np.ndarray, K: np.ndarray, T_world_cam: np.ndarray,
                  width: int, height: int, point_size_m: float = 0.05,
                  max_splat_px: int = 4, min_depth: float = 0.05,
                  max_depth: float = 20.0) -> np.ndarray:
    """(H, W) float32 z-depth in meters of the nearest map point per pixel; 0 = none."""
    depth, _ = _project(points_world, K, T_world_cam, width, height, point_size_m,
                        max_splat_px, min_depth, max_depth)
    return depth


def visible_points(points_world: np.ndarray, K: np.ndarray, T_world_cam: np.ndarray,
                   width: int, height: int, point_size_m: float = 0.05,
                   max_splat_px: int = 4, min_depth: float = 0.05, max_depth: float = 20.0,
                   tolerance_m: float = 0.10) -> np.ndarray:
    """(N,) bool: the point is in the image and not hidden behind a nearer map surface
    (its depth within tolerance_m of the z-buffer at its own pixel)."""
    depth, (idx, z, pix) = _project(points_world, K, T_world_cam, width, height,
                                    point_size_m, max_splat_px, min_depth, max_depth)
    out = np.zeros(len(points_world), dtype=bool)
    out[idx] = z <= depth.reshape(-1)[pix] + tolerance_m
    return out


def _project(points_world, K, T_world_cam, width, height, point_size_m, max_splat_px,
             min_depth, max_depth):
    pts = np.asarray(points_world, dtype=np.float64).reshape(-1, 3)
    T_cw = np.linalg.inv(np.asarray(T_world_cam, dtype=np.float64))
    pc = pts @ T_cw[:3, :3].T + T_cw[:3, 3]
    z = pc[:, 2]
    keep = (z > min_depth) & (z < max_depth)
    idx = np.nonzero(keep)[0]
    pc, z = pc[keep], z[keep]
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    u = np.round(fx * pc[:, 0] / z + cx).astype(np.int64)
    v = np.round(fy * pc[:, 1] / z + cy).astype(np.int64)
    inside = (u >= 0) & (u < width) & (v >= 0) & (v < height)
    idx, z, u, v = idx[inside], z[inside], u[inside], v[inside]
    pix = v * width + u
    # footprint radius in pixels: half the point's width at its depth, rounded
    r = np.clip(np.round(0.5 * point_size_m * 0.5 * (fx + fy) / z), 0, max_splat_px).astype(np.int64)
    all_pix, all_z = [pix], [z]
    for rr in range(1, int(r.max(initial=0)) + 1):
        sel = r >= rr
        us, vs, zs = u[sel], v[sel], z[sel]
        for dv in range(-rr, rr + 1):
            for du in range(-rr, rr + 1):
                if max(abs(du), abs(dv)) != rr:          # ring rr only: each offset once
                    continue
                uu, vv = us + du, vs + dv
                ok = (uu >= 0) & (uu < width) & (vv >= 0) & (vv < height)
                all_pix.append(vv[ok] * width + uu[ok])
                all_z.append(zs[ok])
    P, Z = np.concatenate(all_pix), np.concatenate(all_z)
    buf = np.full(width * height, np.inf)
    _scatter_min(buf, P, Z)
    buf[~np.isfinite(buf)] = 0.0
    return buf.reshape(height, width).astype(np.float32), (idx, z, pix)


def _scatter_min(buf: np.ndarray, pix: np.ndarray, z: np.ndarray) -> None:
    """buf[p] = min(buf[p], z) for every (p, z): sort by (pixel, depth), keep the first."""
    order = np.lexsort((z, pix))
    p, zz = pix[order], z[order]
    first = np.ones(len(p), dtype=bool)
    first[1:] = p[1:] != p[:-1]
    buf[p[first]] = np.minimum(buf[p[first]], zz[first])


# ── point cloud files ───────────────────────────────────────────────────────────

def read_cloud(path: Path) -> np.ndarray:
    """(N, 3) float64 from a .ply (binary little endian) or .pcd (ascii / binary)."""
    path = Path(path)
    if path.suffix.lower() == '.pcd':
        return read_pcd(path)
    from gs_explore.core.runpkg import read_points_ply

    return read_points_ply(path)


def read_pcd(path: Path) -> np.ndarray:
    """x, y, z of a PCD v0.7 file with DATA ascii or binary (not binary_compressed)."""
    with open(path, 'rb') as fh:
        header = {}
        while True:
            line = fh.readline()
            if not line:
                raise ValueError(f'{path}: truncated PCD header')
            tok = line.decode('ascii', 'replace').strip().split()
            if not tok or tok[0].startswith('#'):
                continue
            header[tok[0].upper()] = tok[1:]
            if tok[0].upper() == 'DATA':
                break
        fields = header['FIELDS']
        sizes = [int(s) for s in header['SIZE']]
        types = header['TYPE']
        counts = [int(c) for c in header.get('COUNT', ['1'] * len(fields))]
        n = int(header['POINTS'][0])
        mode = header['DATA'][0].lower()
        if mode == 'ascii':
            data = np.loadtxt(fh, dtype=np.float64, ndmin=2)
            cols, c = {}, 0
            for name, cnt in zip(fields, counts):
                cols[name] = c
                c += cnt
            xyz = data[:n, [cols['x'], cols['y'], cols['z']]]
        elif mode == 'binary':
            kinds = {'F': 'f', 'I': 'i', 'U': 'u'}
            dtype = np.dtype([(name, f'<{kinds[t]}{s}', (cnt,) if cnt > 1 else ())
                              for name, s, t, cnt in zip(fields, sizes, types, counts)])
            data = np.frombuffer(fh.read(n * dtype.itemsize), dtype=dtype, count=n)
            xyz = np.stack([data['x'], data['y'], data['z']], 1).astype(np.float64)
        else:
            raise ValueError(f'{path}: PCD DATA {mode} is not supported (save as binary or ascii)')
    return xyz[np.all(np.isfinite(xyz), axis=1)]


def lidar_depth_for(points_world: np.ndarray, K: np.ndarray, T_world_cam: np.ndarray,
                    width: int, height: int, cfg=None) -> np.ndarray:
    """project_depth with the depth_sup section's settings (defaults if cfg is None)."""
    if cfg is None:
        return project_depth(points_world, K, T_world_cam, width, height)
    return project_depth(points_world, K, T_world_cam, width, height, cfg.point_size_m,
                         cfg.max_splat_px, 0.05, cfg.max_depth_m)


def transform_cloud(points: np.ndarray, T: Optional[np.ndarray]) -> np.ndarray:
    if T is None:
        return points
    T = np.asarray(T, dtype=np.float64)
    return points @ T[:3, :3].T + T[:3, 3]


__all__ = ['project_depth', 'visible_points', 'read_cloud', 'read_pcd', 'lidar_depth_for',
           'transform_cloud']
