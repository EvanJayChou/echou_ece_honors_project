"""Register a run's LiDAR map to the held-out session's map (design §6.1 `align`).

Point-to-plane ICP, initial guess identity: every run starts from the same marked pose
(fair-comparison rule 3), and each GLIM session starts at its own origin, so the maps
already overlap closely. Fails loudly below the configured fitness / above the RMSE.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from gs_explore.core.config import AlignCfg
from gs_explore.core.runpkg import RunPackage, voxel_downsample, write_alignment


class AlignmentError(RuntimeError):
    pass


@dataclass
class IcpResult:
    T_target_source: np.ndarray
    fitness: float          # share of source points with a correspondence
    rmse: float             # point-to-plane residual over correspondences (m)
    iterations: int


def estimate_normals(pts: np.ndarray, k: int) -> np.ndarray:
    from scipy.spatial import cKDTree

    k = min(k, len(pts))
    _, idx = cKDTree(pts).query(pts, k=k)
    nb = pts[idx] - pts[idx].mean(axis=1, keepdims=True)
    cov = np.einsum('nki,nkj->nij', nb, nb)
    _, vecs = np.linalg.eigh(cov)
    return vecs[:, :, 0]                       # smallest-eigenvalue direction


def _rotation(w: np.ndarray) -> np.ndarray:
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * Kx + (1 - np.cos(th)) * Kx @ Kx


def icp_point_to_plane(source: np.ndarray, target: np.ndarray, cfg: AlignCfg,
                       init: np.ndarray = None) -> IcpResult:
    from scipy.spatial import cKDTree

    src = voxel_downsample(source, cfg.voxel_m)
    tgt = voxel_downsample(target, cfg.voxel_m)
    if len(src) < 10 or len(tgt) < 10:
        raise AlignmentError('too few points to align')
    normals = estimate_normals(tgt, cfg.normal_neighbors)
    tree = cKDTree(tgt)
    T = np.eye(4) if init is None else np.array(init, dtype=np.float64)
    it = 0
    for it in range(1, cfg.iterations + 1):
        p = src @ T[:3, :3].T + T[:3, 3]
        d, j = tree.query(p, k=1, distance_upper_bound=cfg.max_correspondence_m)
        ok = np.isfinite(d)
        if ok.sum() < 6:
            raise AlignmentError('ICP lost correspondences; are the maps from the same room?')
        p, q, n = p[ok], tgt[j[ok]], normals[j[ok]]
        r = np.einsum('ij,ij->i', p - q, n)
        A = np.hstack([np.cross(p, n), n])        # d(residual)/d[w, t]
        x = np.linalg.lstsq(A, -r, rcond=None)[0]
        dT = np.eye(4)
        dT[:3, :3] = _rotation(x[:3])
        dT[:3, 3] = x[3:]
        T = dT @ T
        if np.linalg.norm(x[:3]) < 1e-6 and np.linalg.norm(x[3:]) < 1e-5:
            break
    p = src @ T[:3, :3].T + T[:3, 3]
    d, j = tree.query(p, k=1, distance_upper_bound=cfg.max_correspondence_m)
    ok = np.isfinite(d)
    res = np.einsum('ij,ij->i', p[ok] - tgt[j[ok]], normals[j[ok]])
    rmse = float(np.sqrt(np.mean(res ** 2))) if ok.any() else float('inf')
    return IcpResult(T, float(ok.mean()), rmse, it)


def align_run(run: RunPackage, reference: RunPackage, cfg: AlignCfg) -> IcpResult:
    if run.root.resolve() == reference.root.resolve():
        T, res = np.eye(4), IcpResult(np.eye(4), 1.0, 0.0, 0)
    else:
        res = icp_point_to_plane(run.map_points(), reference.map_points(), cfg)
        T = res.T_target_source
    if res.fitness < cfg.min_fitness or res.rmse > cfg.max_rmse_m:
        raise AlignmentError(
            f'{run.run_id} -> {reference.run_id}: fitness {res.fitness:.2f} '
            f'(min {cfg.min_fitness}), rmse {res.rmse:.3f} m (max {cfg.max_rmse_m}); '
            'check that both runs used the same start pose and room')
    write_alignment(run.root, T, reference.run_id, res.fitness, res.rmse,
                    {'iterations': res.iterations, 'method': 'icp_point_to_plane'})
    return res
