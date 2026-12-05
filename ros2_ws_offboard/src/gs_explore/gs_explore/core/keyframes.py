"""The ONE keyframe rule (design §3), used online, offline and for every arm.

A frame becomes a keyframe when the camera has moved at least `min_translation_m` or
rotated at least `min_rotation_rad` (full 3D angle) since the last keyframe, and it
is sharp enough (variance of the Laplacian >= `min_laplacian_var`, if set). The first
sharp frame is always a keyframe. A rejected blurry frame does not reset the motion
reference, so the next sharp frame is taken instead.
"""

from __future__ import annotations

from typing import Iterable, List, Optional

import numpy as np

from gs_explore.core.geometry import rotation_angle


def laplacian_variance(rgb: np.ndarray) -> float:
    """Sharpness score of an (H, W, 3) uint8 or (H, W) image: var of the 4-neighbor Laplacian."""
    img = np.asarray(rgb, dtype=np.float32)
    if img.ndim == 3:
        img = img @ np.array([0.299, 0.587, 0.114], dtype=np.float32)
    lap = (img[1:-1, :-2] + img[1:-1, 2:] + img[:-2, 1:-1] + img[2:, 1:-1]
           - 4.0 * img[1:-1, 1:-1])
    return float(lap.var())


class KeyframeSelector:
    def __init__(self, min_translation_m: float, min_rotation_rad: float,
                 min_laplacian_var: Optional[float] = None):
        self.min_translation_m = min_translation_m
        self.min_rotation_rad = min_rotation_rad
        self.min_laplacian_var = min_laplacian_var
        self._last: Optional[np.ndarray] = None

    @classmethod
    def from_cfg(cls, cfg) -> 'KeyframeSelector':
        return cls(cfg.min_translation_m, cfg.min_rotation_rad, cfg.min_laplacian_var)

    @property
    def needs_sharpness(self) -> bool:
        return self.min_laplacian_var is not None

    def consider(self, T_world_cam: np.ndarray, sharpness: Optional[float] = None) -> bool:
        """Return True (and update the reference) if this frame is a keyframe."""
        if self.min_laplacian_var is not None:
            if sharpness is None:
                raise ValueError('sharpness required when min_laplacian_var is set')
            if sharpness < self.min_laplacian_var:
                return False
        if self._last is not None:
            dt = np.linalg.norm(T_world_cam[:3, 3] - self._last[:3, 3])
            dr = rotation_angle(self._last[:3, :3].T @ T_world_cam[:3, :3])
            if dt < self.min_translation_m and dr < self.min_rotation_rad:
                return False
        self._last = np.array(T_world_cam, dtype=np.float64)
        return True


def select_keyframes(poses: np.ndarray, selector: KeyframeSelector,
                     sharpness: Optional[Iterable[float]] = None) -> List[int]:
    """Indices of keyframes among poses (N, 4, 4), in order."""
    sharp = list(sharpness) if sharpness is not None else [None] * len(poses)
    if len(sharp) != len(poses):
        raise ValueError('sharpness and poses differ in length')
    return [i for i, (T, s) in enumerate(zip(poses, sharp)) if selector.consider(T, s)]


def evenly_subsample(indices: List[int], max_count: int) -> List[int]:
    """Deterministically keep at most max_count indices, spread evenly."""
    if len(indices) <= max_count:
        return list(indices)
    pick = np.linspace(0, len(indices) - 1, max_count).round().astype(int)
    return [indices[i] for i in np.unique(pick)]


def split_holdout(keyframes: List[int], every: int):
    """(train, test): every `every`-th keyframe is a test view (none if every <= 1)."""
    if every <= 1:
        return list(keyframes), []
    test = keyframes[every - 1::every]
    held = set(test)
    return [k for k in keyframes if k not in held], test
