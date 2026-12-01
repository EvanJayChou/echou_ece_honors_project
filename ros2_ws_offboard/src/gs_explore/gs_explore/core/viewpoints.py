"""Candidate viewpoints on the 2D grid, their camera poses, and selection (design §4.4).

Candidates are planar robot poses (x, y, yaw) on a lattice of reachable, inflated-free
cells. The OAK-D's height and tilt are fixed on the rover, so a candidate's camera
pose is the robot's planar pose composed with the mount extrinsic T_base_cam.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Sequence, Tuple

import numpy as np

from gs_explore.core.config import PlannerCfg
from gs_explore.core.geometry import invert_pose, planar_pose, yaw_from_rotmat
from gs_explore.core.occupancy import OccupancyGrid


@dataclass
class Candidate:
    x: float
    y: float
    yaw: float
    path_m: float


def robot_planar_pose(T_world_base: np.ndarray) -> Tuple[float, float, float, float]:
    """(x, y, z, yaw) of the base."""
    return (float(T_world_base[0, 3]), float(T_world_base[1, 3]), float(T_world_base[2, 3]),
            yaw_from_rotmat(T_world_base[:3, :3]))


def base_from_camera(T_world_cam: np.ndarray, T_base_cam: np.ndarray) -> np.ndarray:
    return T_world_cam @ invert_pose(T_base_cam)


def generate_candidates(grid: OccupancyGrid, traversable: np.ndarray, path_dist: np.ndarray,
                        cfg: PlannerCfg, avoid_xy: Sequence[Sequence[float]],
                        rng: np.random.Generator) -> List[Candidate]:
    stride = max(1, int(round(cfg.candidate_spacing_m / grid.resolution)))
    ok = traversable & np.isfinite(path_dist)
    rows, cols = np.nonzero(ok)
    on_lattice = (rows % stride == 0) & (cols % stride == 0)
    rows, cols = rows[on_lattice], cols[on_lattice]
    if len(rows) == 0:
        return []
    xy = grid.cell_to_world(np.stack([rows, cols], 1))
    keep = np.ones(len(xy), dtype=bool)
    for a in avoid_xy:
        keep &= np.linalg.norm(xy - np.asarray(a, dtype=np.float64)[:2], axis=1) >= cfg.min_goal_separation_m
    xy, dist = xy[keep], path_dist[rows[keep], cols[keep]]
    yaws = 2.0 * np.pi * np.arange(cfg.headings) / cfg.headings
    cands = [Candidate(float(p[0]), float(p[1]), float(y), float(d))
             for p, d in zip(xy, dist) for y in yaws]
    if len(cands) > cfg.max_candidates:
        pick = np.sort(rng.choice(len(cands), size=cfg.max_candidates, replace=False))
        cands = [cands[i] for i in pick]
    return cands


def candidate_camera_poses(cands: Sequence[Candidate], base_z: float,
                           T_base_cam: np.ndarray) -> np.ndarray:
    """(C, 4, 4) camera poses for planar candidates at the robot's current base height."""
    return np.stack([planar_pose(c.x, c.y, base_z, c.yaw) @ T_base_cam for c in cands])


def score_candidates(cands: Sequence[Candidate], info: np.ndarray, cfg: PlannerCfg) -> np.ndarray:
    path = np.array([c.path_m for c in cands])
    return cfg.info_weight * np.asarray(info, dtype=np.float64) - cfg.distance_weight * path
