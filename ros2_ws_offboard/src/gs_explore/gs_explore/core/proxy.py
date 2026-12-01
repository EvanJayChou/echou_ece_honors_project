"""Cheap uncertainty proxy: per-voxel view counts by direction (design §4.7).

The onboard fallback when the Jetson can't run the 3DGS mapper and GauSS-MI. NumPy only:
no PyTorch, no GPU. It mirrors GauSS-MI's structure, with "how often and from which
directions was this voxel seen" in place of "how well does the splat explain the
images", so that the two can be compared afterwards (`gs-explore proxy-eval`).

State. The depth of every keyframe is back-projected (every `depth_stride`-th pixel)
and binned into voxels of `voxel_m`. Each voxel keeps view counts in the same four
world-frame direction channels as GauSS-MI (+x, +y, -x, -y). A keyframe adds to each
voxel it hits, once per keyframe, the mean directional coefficient of its hits there
(|d_x| on the +x or -x channel, |d_y| on +y or -y, d = unit camera-to-point ray).

Uncertainty. u_vk = exp(-n_vk / saturation_views), from 1 (never seen from direction
k) to 0. The GauSS-MI analog of "probability reliable" is P_vk = 1 - u_vk.

Information of a candidate view. Splat every voxel into a z-buffer at the candidate's
camera (footprint f * voxel_m / z pixels, at most `max_footprint_px`). The nearest
voxel at each pixel contributes

    f_v(view) = sum_k coeff_k(view, v) * u_vk

and pixels showing no voxel contribute `unseen_pixel_value` (0 = like GauSS-MI, which
only scores what's already mapped). I(view) is the per-pixel mean, as in GauSS-MI.

Done. Same rule as GauSS-MI: the smoothed share of voxels whose mean P over the four
channels exceeds done_prob.
"""

from __future__ import annotations

from typing import Tuple

import numpy as np

from gs_explore.core.geometry import backproject_depth, invert_pose

CHANNELS = 4


def directional_coeffs_np(points: np.ndarray, centers: np.ndarray) -> np.ndarray:
    """(N, 3) points, (C, 3) camera centers -> (C, N, 4) weights for +x, +y, -x, -y.
    Same definition as uncertainty.directional_coeffs (torch)."""
    d = points[None] - centers[:, None]
    d = d / np.maximum(np.linalg.norm(d, axis=-1, keepdims=True), 1e-9)
    ax, ay = np.abs(d[..., 0]), np.abs(d[..., 1])
    return np.stack([np.where(d[..., 0] >= 0, ax, 0.0), np.where(d[..., 1] >= 0, ay, 0.0),
                     np.where(d[..., 0] < 0, ax, 0.0), np.where(d[..., 1] < 0, ay, 0.0)], -1)


def _keys(ijk: np.ndarray) -> np.ndarray:
    """Pack integer voxel indices (|i| < 2^20) into one int64."""
    o = ijk.astype(np.int64) + (1 << 20)
    return (o[:, 0] << 42) | (o[:, 1] << 21) | o[:, 2]


class ViewCountProxy:
    def __init__(self, voxel_m: float, saturation_views: float, depth_stride: int,
                 depth_min_m: float, depth_max_m: float, unseen_pixel_value: float = 0.0,
                 max_footprint_px: int = 3, done_prob: float = 0.7, done_fraction: float = 0.75,
                 done_smoothing: float = 0.95):
        self.voxel = float(voxel_m)
        self.n0 = float(saturation_views)
        self.stride = int(depth_stride)
        self.dmin, self.dmax = float(depth_min_m), float(depth_max_m)
        self.unseen = float(unseen_pixel_value)
        self.max_fp = int(max_footprint_px)
        self.done_prob, self.done_frac, self.done_s = done_prob, done_fraction, done_smoothing
        self.keys = np.zeros(0, dtype=np.int64)          # sorted
        self.centers = np.zeros((0, 3))
        self.counts = np.zeros((0, CHANNELS))
        self.done_smoothed = 0.0
        self.updates = 0

    @classmethod
    def from_cfg(cls, cfg) -> 'ViewCountProxy':
        """From a Config with an `uncertainty.proxy` section."""
        u, p = cfg.uncertainty, cfg.uncertainty.proxy
        return cls(p.voxel_m, p.saturation_views, p.depth_stride, cfg.camera.depth_min_m,
                   cfg.camera.depth_max_m, p.unseen_pixel_value, p.max_footprint_px,
                   u.done_prob, u.done_fraction, u.done_smoothing)

    @property
    def num_voxels(self) -> int:
        return len(self.keys)

    # ── state ──
    def integrate(self, depth_m: np.ndarray, K: np.ndarray, T_world_cam: np.ndarray) -> int:
        """Fold one keyframe's depth in. Returns how many voxels it touched."""
        pts, _, _, _ = backproject_depth(depth_m, K, T_world_cam, self.stride, self.dmin, self.dmax)
        if len(pts) == 0:
            return 0
        self.updates += 1
        ijk = np.floor(pts / self.voxel).astype(np.int64)
        keys = _keys(ijk)
        coeff = directional_coeffs_np(pts, T_world_cam[None, :3, 3])[0]        # (N, 4)
        uk, first, inv, cnt = np.unique(keys, return_index=True, return_inverse=True,
                                        return_counts=True)
        inv = inv.reshape(-1)
        add = np.zeros((len(uk), CHANNELS))
        np.add.at(add, inv, coeff)
        add /= cnt[:, None]                                                    # once per keyframe
        centers = (ijk[first] + 0.5) * self.voxel

        pos = np.searchsorted(self.keys, uk)
        found = (pos < len(self.keys)) & (self.keys[np.minimum(pos, len(self.keys) - 1)] == uk) \
            if len(self.keys) else np.zeros(len(uk), dtype=bool)
        self.counts[pos[found]] += add[found]
        new = ~found
        if new.any():
            keys_all = np.concatenate([self.keys, uk[new]])
            order = np.argsort(keys_all, kind='stable')
            self.keys = keys_all[order]
            self.centers = np.concatenate([self.centers, centers[new]])[order]
            self.counts = np.concatenate([self.counts, add[new]])[order]
        return len(uk)

    def uncertainty(self) -> np.ndarray:
        """(M, 4) u_vk in [0, 1]."""
        return np.exp(-self.counts / self.n0)

    def uncertainty_at(self, points: np.ndarray) -> np.ndarray:
        """(N,) mean u over the four channels at arbitrary points; 1 where never seen."""
        out = np.ones(len(points))
        if len(self.keys) == 0 or len(points) == 0:
            return out
        k = _keys(np.floor(points / self.voxel).astype(np.int64))
        pos = np.minimum(np.searchsorted(self.keys, k), len(self.keys) - 1)
        hit = self.keys[pos] == k
        out[hit] = self.uncertainty()[pos[hit]].mean(-1)
        return out

    # ── scoring ──
    def information(self, T_world_cams: np.ndarray, K: np.ndarray, width: int,
                    height: int) -> np.ndarray:
        """(C,) mean per-pixel information of candidate camera poses (C, 4, 4)."""
        T_world_cams = np.asarray(T_world_cams, dtype=np.float64)
        out = np.full(len(T_world_cams), self.unseen)
        if len(self.keys) == 0:
            return out
        u = self.uncertainty()
        coeff = directional_coeffs_np(self.centers, T_world_cams[:, :3, 3])     # (C, M, 4)
        f_all = (coeff * u[None]).sum(-1)                                      # (C, M)
        for c, T in enumerate(T_world_cams):
            out[c] = self._render_mean(invert_pose(T), K, width, height, f_all[c])
        return out

    def _render_mean(self, T_cam_world, K, w, h, f) -> float:
        p = self.centers @ T_cam_world[:3, :3].T + T_cam_world[:3, 3]
        z = p[:, 2]
        ok = (z > self.dmin) & (z < self.dmax)
        if not ok.any():
            return self.unseen
        p, z, f = p[ok], z[ok], f[ok]
        u = K[0, 0] * p[:, 0] / z + K[0, 2]
        v = K[1, 1] * p[:, 1] / z + K[1, 2]
        r = np.minimum(np.ceil(0.5 * K[0, 0] * self.voxel / z), self.max_fp).astype(np.int64)
        ui, vi = np.round(u).astype(np.int64), np.round(v).astype(np.int64)
        near = (ui + r >= 0) & (ui - r < w) & (vi + r >= 0) & (vi - r < h)
        if not near.any():
            return self.unseen
        ui, vi, z, f, r = ui[near], vi[near], z[near], f[near], r[near]
        pix, zs, fs = [], [], []
        R = int(r.max())
        for dy in range(-R, R + 1):
            for dx in range(-R, R + 1):
                m = r >= max(abs(dx), abs(dy))
                x, y = ui[m] + dx, vi[m] + dy
                inside = (x >= 0) & (x < w) & (y >= 0) & (y < h)
                pix.append((y * w + x)[inside])
                zs.append(z[m][inside])
                fs.append(f[m][inside])
        pix, zs, fs = np.concatenate(pix), np.concatenate(zs), np.concatenate(fs)
        if len(pix) == 0:
            return self.unseen
        order = np.lexsort((zs, pix))                       # by pixel, then nearest first
        pix, fs = pix[order], fs[order]
        first = np.ones(len(pix), dtype=bool)
        first[1:] = pix[1:] != pix[:-1]
        covered = int(first.sum())
        return float((fs[first].sum() + self.unseen * (w * h - covered)) / (w * h))

    def done(self) -> Tuple[float, float, bool]:
        """(raw fraction, smoothed fraction, done?): voxels with mean P = 1 - u > done_prob."""
        raw = float(((1.0 - self.uncertainty()).mean(-1) > self.done_prob).mean()) \
            if len(self.keys) else 0.0
        s = self.done_s
        self.done_smoothed = s * self.done_smoothed + (1 - s) * raw
        return raw, self.done_smoothed, self.updates >= 2 and self.done_smoothed > self.done_frac

    def save_npz(self, path) -> None:
        np.savez_compressed(path, centers=self.centers.astype(np.float32),
                            counts=self.counts.astype(np.float32), voxel_m=self.voxel)
