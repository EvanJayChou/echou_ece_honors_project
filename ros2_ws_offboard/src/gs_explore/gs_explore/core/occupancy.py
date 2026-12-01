"""2D occupancy grid for candidate viewpoints (design §4.4, step 5).

Built from depth rays here (replay mode, or any source without slam_toolbox's /map);
a live transport can instead fill it from /map with `set_from_occupancy`. Cells are
counted, not log-odds: a cell is occupied if at least `occ_ratio` of its hits were
obstacles, free if it was only ever crossed, unknown otherwise.

Indexing: grid[row, col] with row = y, col = x; cell (0, 0) has its corner at `origin`.
"""

from __future__ import annotations

from typing import Optional, Tuple

import numpy as np

UNKNOWN, FREE, OCCUPIED = 0, 1, 2


class OccupancyGrid:
    def __init__(self, resolution: float, extent_m: float, center_xy, occ_ratio: float = 0.3):
        self.resolution = float(resolution)
        self.size = int(np.ceil(extent_m / resolution))
        self.origin = np.asarray(center_xy, dtype=np.float64) - self.size * self.resolution / 2.0
        self.occ_ratio = occ_ratio
        self.free = np.zeros((self.size, self.size), dtype=np.int32)
        self.occ = np.zeros((self.size, self.size), dtype=np.int32)

    # ── coordinates ──
    def world_to_cell(self, xy: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """(M, 2) world xy -> ((M, 2) int [row, col], (M,) inside mask)."""
        ij = np.floor((np.asarray(xy, dtype=np.float64) - self.origin) / self.resolution).astype(np.int64)
        rc = ij[:, ::-1]
        inside = np.all((rc >= 0) & (rc < self.size), axis=1)
        return rc, inside

    def cell_to_world(self, rc: np.ndarray) -> np.ndarray:
        """(M, 2) [row, col] -> (M, 2) xy of the cell centers."""
        rc = np.asarray(rc)
        return self.origin + (rc[:, ::-1] + 0.5) * self.resolution

    # ── updates ──
    def integrate_rays(self, origin_xy, ends_xy: np.ndarray, end_is_obstacle: np.ndarray) -> None:
        """Mark cells crossed by each ray free; obstacle endpoints occupied, others free."""
        ends_xy = np.asarray(ends_xy, dtype=np.float64).reshape(-1, 2)
        if len(ends_xy) == 0:
            return
        o = np.asarray(origin_xy, dtype=np.float64)
        d = ends_xy - o
        dist = np.linalg.norm(d, axis=1)
        n = np.maximum(np.ceil(dist / (0.5 * self.resolution)).astype(np.int64), 1)
        ray = np.repeat(np.arange(len(ends_xy)), n)
        k = np.arange(n.sum()) - np.repeat(np.cumsum(n) - n, n)
        frac = (k / n[ray])[:, None]                       # [0, 1): endpoint excluded
        samples = o + frac * d[ray]
        rc, inside = self.world_to_cell(samples)
        end_rc, end_in = self.world_to_cell(ends_xy)
        is_obst = np.asarray(end_is_obstacle, dtype=bool)
        lin = lambda c: c[:, 0] * self.size + c[:, 1]       # noqa: E731
        occ_lin = np.unique(lin(end_rc[is_obst & end_in]))
        # A cell hit by an obstacle in this update isn't also counted as crossed.
        free_lin = np.setdiff1d(np.unique(lin(rc[inside])), occ_lin)
        floor_lin = np.setdiff1d(np.unique(lin(end_rc[~is_obst & end_in])), occ_lin)
        for cells, arr in ((free_lin, self.free), (floor_lin, self.free), (occ_lin, self.occ)):
            if len(cells):
                arr.reshape(-1)[cells] += 1

    def set_from_occupancy(self, values: np.ndarray, resolution: float, origin_xy,
                           occupied_threshold: int = 65) -> None:
        """Copy a ROS nav_msgs/OccupancyGrid (row-major, -1 unknown, 0..100) into this grid."""
        self.resolution = float(resolution)
        h, w = values.shape
        if h != w:
            pad = max(h, w)
            full = -np.ones((pad, pad), dtype=values.dtype)
            full[:h, :w] = values
            values = full
        self.size = values.shape[0]
        self.origin = np.asarray(origin_xy, dtype=np.float64)
        self.free = ((values >= 0) & (values < occupied_threshold)).astype(np.int32)
        self.occ = (values >= occupied_threshold).astype(np.int32)

    # ── queries ──
    def state(self) -> np.ndarray:
        total = self.free + self.occ
        st = np.full(self.free.shape, UNKNOWN, dtype=np.uint8)
        occupied = (self.occ > 0) & (self.occ >= self.occ_ratio * np.maximum(total, 1))
        st[(self.free > 0) & ~occupied] = FREE
        st[occupied] = OCCUPIED
        return st

    def traversable(self, inflation_m: float) -> np.ndarray:
        """Known-free cells farther than inflation_m from any occupied cell."""
        from scipy import ndimage

        st = self.state()
        occupied = st == OCCUPIED
        if occupied.any():
            dist = ndimage.distance_transform_edt(~occupied) * self.resolution
        else:
            dist = np.full(st.shape, np.inf)
        return (st == FREE) & (dist > inflation_m)

    def path_distances(self, start_xy, traversable: np.ndarray,
                       snap_radius_m: float = 0.5) -> np.ndarray:
        """Shortest 8-connected path length (m) from start to every cell; inf if unreachable.

        If the start cell isn't traversable (e.g. the robot is inside the inflation
        margin), the nearest traversable cell within snap_radius_m is used instead.
        """
        from scipy.sparse import coo_matrix
        from scipy.sparse.csgraph import dijkstra

        out = np.full(traversable.shape, np.inf)
        start = self._snap(start_xy, traversable, snap_radius_m)
        if start is None:
            return out
        idx = -np.ones(traversable.shape, dtype=np.int64)
        cells = np.argwhere(traversable)
        idx[cells[:, 0], cells[:, 1]] = np.arange(len(cells))
        rows, cols, wts = [], [], []
        for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
            a = cells
            b = cells + [dr, dc]
            ok = np.all((b >= 0) & (b < traversable.shape), axis=1)
            a, b = a[ok], b[ok]
            ok = traversable[b[:, 0], b[:, 1]]
            a, b = a[ok], b[ok]
            w = self.resolution * (np.sqrt(2.0) if dr and dc else 1.0)
            rows.append(idx[a[:, 0], a[:, 1]])
            cols.append(idx[b[:, 0], b[:, 1]])
            wts.append(np.full(len(a), w))
        n = len(cells)
        graph = coo_matrix((np.concatenate(wts), (np.concatenate(rows), np.concatenate(cols))),
                           shape=(n, n)).tocsr()
        dist = dijkstra(graph, directed=False, indices=idx[start[0], start[1]])
        out[cells[:, 0], cells[:, 1]] = dist
        return out

    def _snap(self, xy, traversable: np.ndarray, radius_m: float) -> Optional[np.ndarray]:
        rc, inside = self.world_to_cell(np.asarray(xy, dtype=np.float64).reshape(1, 2))
        if not inside[0]:
            return None
        r, c = rc[0]
        if traversable[r, c]:
            return rc[0]
        rad = int(np.ceil(radius_m / self.resolution))
        r0, r1 = max(r - rad, 0), min(r + rad + 1, self.size)
        c0, c1 = max(c - rad, 0), min(c + rad + 1, self.size)
        sub = np.argwhere(traversable[r0:r1, c0:c1])
        if len(sub) == 0:
            return None
        sub = sub + [r0, c0]
        d = np.linalg.norm(sub - [r, c], axis=1)
        if d.min() * self.resolution > radius_m:
            return None
        return sub[np.argmin(d)]


def integrate_depth(grid: OccupancyGrid, depth_m: np.ndarray, K: np.ndarray,
                    T_world_cam: np.ndarray, base_z: float, band: Tuple[float, float],
                    stride: int, depth_min: float, depth_max: float) -> None:
    """Project a depth image into the grid.

    Points between band[0] and band[1] above the floor (base_z) are obstacles; points
    below band[0] are floor (the ray to them is free); points above band[1] are ignored
    (the robot can pass under them).
    """
    from gs_explore.core.geometry import backproject_depth

    pw, _, _, _ = backproject_depth(depth_m, K, T_world_cam, stride, depth_min, depth_max)
    if len(pw) == 0:
        return
    rel = pw[:, 2] - base_z
    keep = rel <= band[1]
    grid.integrate_rays(T_world_cam[:2, 3], pw[keep, :2], rel[keep] >= band[0])
