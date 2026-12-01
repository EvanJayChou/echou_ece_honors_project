"""Run package: the ROS-free interface between `export` and `retrain` (design §6.1).

    <runs_root>/<run_id>/
      manifest.yaml     identity and provenance (see RUN_SCHEMA_VERSION)
      intrinsics.yaml   width, height, fx, fy, cx, cy; images are undistorted (pinhole)
      extrinsics.yaml   T_base_cam, T_lidar_cam (from the bag's /tf_static)
      frames.csv        idx, stamp_ns, rgb, depth, tx ty tz qx qy qz qw (T_world_cam)
      rgb/NNNNNN.png    color (or .jpg), stored as the camera produced it (BGR on disk)
      depth/NNNNNN.png  uint16 depth in camera units (see manifest depth_scale)
      trajectory.txt    GLIM lidar trajectory, TUM, used for path length
      map.ply           LiDAR map in the run's world frame (alignment, coverage)
      alignment.yaml    written by `align`: T_ref_run into the held-out session's frame

The writer builds everything in <run_id>.tmp/ and renames it into place on finalize,
so a crashed export never leaves a package that looks complete.
"""

from __future__ import annotations

import csv
import json
import shutil
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional

import numpy as np
import yaml

from gs_explore.core.geometry import make_pose, rotmat_to_quat

RUN_SCHEMA_VERSION = 1
ARMS = ('frontier', 'nbv', 'nbv_proxy', 'frontier3d', 'heldout', 'teleop')
_CSV_FIELDS = ['idx', 'stamp_ns', 'rgb', 'depth', 'tx', 'ty', 'tz', 'qx', 'qy', 'qz', 'qw']


def _cv2():
    try:
        import cv2
    except ImportError as exc:  # pragma: no cover
        raise ImportError('image I/O needs opencv: pip install opencv-python-headless') from exc
    return cv2


@dataclass(frozen=True)
class Intrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    def K(self) -> np.ndarray:
        return np.array([[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]])

    def scaled(self, downscale: int) -> 'Intrinsics':
        """Intrinsics of an image resized by 1/downscale (pixel-center convention)."""
        if downscale == 1:
            return self
        s = 1.0 / downscale
        return Intrinsics(
            width=self.width // downscale, height=self.height // downscale,
            fx=self.fx * s, fy=self.fy * s,
            cx=(self.cx + 0.5) * s - 0.5, cy=(self.cy + 0.5) * s - 0.5,
        )

    def to_dict(self) -> dict:
        return {'width': int(self.width), 'height': int(self.height),
                **{k: float(getattr(self, k)) for k in ('fx', 'fy', 'cx', 'cy')}}


@dataclass(frozen=True)
class FrameRecord:
    idx: int
    stamp_ns: int
    rgb: str            # path relative to the package
    depth: str
    T_world_cam: np.ndarray


def resize_image(img: np.ndarray, downscale: int, depth: bool = False) -> np.ndarray:
    """Downscale an image by an integer factor. Depth uses nearest (no mixed edges)."""
    if downscale == 1:
        return img
    cv2 = _cv2()
    h, w = img.shape[:2]
    size = (w // downscale, h // downscale)
    interp = cv2.INTER_NEAREST if depth else cv2.INTER_AREA
    return cv2.resize(img, size, interpolation=interp)


class RunPackage:
    """Read-only view of an exported run."""

    def __init__(self, root: Path):
        self.root = Path(root)
        if not (self.root / 'manifest.yaml').is_file():
            raise FileNotFoundError(f'{self.root} is not a run package (no manifest.yaml)')
        self.manifest = yaml.safe_load((self.root / 'manifest.yaml').read_text())
        if self.manifest.get('schema_version') != RUN_SCHEMA_VERSION:
            raise ValueError(f'{self.root}: run package schema '
                             f'{self.manifest.get("schema_version")} != {RUN_SCHEMA_VERSION}')
        self.intrinsics = Intrinsics(**yaml.safe_load((self.root / 'intrinsics.yaml').read_text()))
        ext = yaml.safe_load((self.root / 'extrinsics.yaml').read_text())
        self.T_base_cam = np.array(ext['T_base_cam'], dtype=np.float64)
        self.T_lidar_cam = np.array(ext['T_lidar_cam'], dtype=np.float64)
        self.frames = self._read_frames()

    @property
    def run_id(self) -> str:
        return self.manifest['run_id']

    @property
    def depth_scale(self) -> float:
        return float(self.manifest['depth_scale'])

    def _read_frames(self) -> List[FrameRecord]:
        frames = []
        with open(self.root / 'frames.csv', newline='') as fh:
            for row in csv.DictReader(fh):
                t = [float(row[k]) for k in ('tx', 'ty', 'tz')]
                q = [float(row[k]) for k in ('qx', 'qy', 'qz', 'qw')]
                frames.append(FrameRecord(int(row['idx']), int(row['stamp_ns']), row['rgb'],
                                          row['depth'], make_pose(np.array(t), np.array(q))))
        return frames

    def poses(self) -> np.ndarray:
        return np.stack([f.T_world_cam for f in self.frames]) if self.frames else np.zeros((0, 4, 4))

    def stamps_ns(self) -> np.ndarray:
        return np.array([f.stamp_ns for f in self.frames], dtype=np.int64)

    def load_rgb(self, i: int) -> np.ndarray:
        """uint8 (H, W, 3) in RGB order."""
        cv2 = _cv2()
        bgr = cv2.imread(str(self.root / self.frames[i].rgb), cv2.IMREAD_COLOR)
        if bgr is None:
            raise IOError(f'cannot read {self.frames[i].rgb}')
        return bgr[:, :, ::-1].copy()

    def load_depth_m(self, i: int) -> np.ndarray:
        """float32 (H, W) meters; 0 = no depth."""
        cv2 = _cv2()
        raw = cv2.imread(str(self.root / self.frames[i].depth), cv2.IMREAD_UNCHANGED)
        if raw is None or raw.dtype != np.uint16:
            raise IOError(f'cannot read 16-bit depth {self.frames[i].depth}')
        return raw.astype(np.float32) * self.depth_scale

    def load_alignment(self) -> dict:
        path = self.root / 'alignment.yaml'
        if not path.is_file():
            raise FileNotFoundError(f'{path} missing: run `gs-explore align` for this run first')
        data = yaml.safe_load(path.read_text())
        data['T_ref_run'] = np.array(data['T_ref_run'], dtype=np.float64)
        return data

    def map_points(self) -> np.ndarray:
        return read_points_ply(self.root / 'map.ply')

    def decisions(self) -> List[dict]:
        """The onboard planner's Decisions recorded in the bag (decisions.jsonl), if any."""
        path = self.root / 'decisions.jsonl'
        if not path.is_file():
            return []
        return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


class RunPackageWriter:
    """Builds a run package in <root>.tmp and renames it to <root> on finalize()."""

    def __init__(self, runs_root: Path, run_id: str, rgb_format: str = 'png'):
        self.final = Path(runs_root) / run_id
        if self.final.exists():
            raise FileExistsError(f'{self.final} already exists; delete it to re-export')
        self.tmp = self.final.with_name(run_id + '.tmp')
        if self.tmp.exists():
            shutil.rmtree(self.tmp)
        (self.tmp / 'rgb').mkdir(parents=True)
        (self.tmp / 'depth').mkdir()
        self.run_id = run_id
        self.rgb_ext = '.png' if rgb_format == 'png' else '.jpg'
        self._rows: List[dict] = []

    @property
    def num_frames(self) -> int:
        return len(self._rows)

    def add_frame(self, stamp_ns: int, bgr: np.ndarray, depth_u16: np.ndarray,
                  T_world_cam: np.ndarray) -> None:
        cv2 = _cv2()
        idx = len(self._rows)
        rgb_rel = f'rgb/{idx:06d}{self.rgb_ext}'
        depth_rel = f'depth/{idx:06d}.png'
        params = [cv2.IMWRITE_JPEG_QUALITY, 95] if self.rgb_ext == '.jpg' else []
        if not cv2.imwrite(str(self.tmp / rgb_rel), bgr, params):
            raise IOError(f'failed to write {rgb_rel}')
        if depth_u16.dtype != np.uint16:
            raise TypeError('depth must be uint16')
        if not cv2.imwrite(str(self.tmp / depth_rel), depth_u16):
            raise IOError(f'failed to write {depth_rel}')
        q = rotmat_to_quat(T_world_cam[:3, :3])
        t = T_world_cam[:3, 3]
        self._rows.append({'idx': idx, 'stamp_ns': int(stamp_ns), 'rgb': rgb_rel,
                           'depth': depth_rel,
                           **{k: f'{v:.9f}' for k, v in zip(('tx', 'ty', 'tz'), t)},
                           **{k: f'{v:.9f}' for k, v in zip(('qx', 'qy', 'qz', 'qw'), q)}})

    def write_file(self, rel: str, src: Path) -> None:
        shutil.copyfile(src, self.tmp / rel)

    def write_points(self, rel: str, pts: np.ndarray) -> None:
        write_points_ply(self.tmp / rel, pts)

    def finalize(self, manifest: dict, intrinsics: Intrinsics, T_base_cam: np.ndarray,
                 T_lidar_cam: np.ndarray) -> Path:
        if not self._rows:
            raise ValueError('no frames were exported')
        with open(self.tmp / 'frames.csv', 'w', newline='') as fh:
            writer = csv.DictWriter(fh, fieldnames=_CSV_FIELDS)
            writer.writeheader()
            writer.writerows(self._rows)
        (self.tmp / 'intrinsics.yaml').write_text(yaml.safe_dump(intrinsics.to_dict()))
        (self.tmp / 'extrinsics.yaml').write_text(yaml.safe_dump({
            'T_base_cam': np.asarray(T_base_cam).tolist(),
            'T_lidar_cam': np.asarray(T_lidar_cam).tolist(),
        }))
        manifest = {'schema_version': RUN_SCHEMA_VERSION, 'run_id': self.run_id,
                    'num_frames': len(self._rows), **manifest}
        (self.tmp / 'manifest.yaml').write_text(yaml.safe_dump(manifest, sort_keys=False))
        self.tmp.rename(self.final)
        return self.final

    def abort(self) -> None:
        shutil.rmtree(self.tmp, ignore_errors=True)


def write_alignment(run_root: Path, T_ref_run: np.ndarray, reference_run_id: str,
                    fitness: float, rmse: float, extra: Optional[dict] = None) -> None:
    data = {'reference_run_id': reference_run_id, 'T_ref_run': np.asarray(T_ref_run).tolist(),
            'fitness': float(fitness), 'rmse_m': float(rmse), **(extra or {})}
    tmp = Path(run_root) / 'alignment.yaml.tmp'
    tmp.write_text(yaml.safe_dump(data, sort_keys=False))
    tmp.rename(Path(run_root) / 'alignment.yaml')


# ── Point cloud PLY (binary little endian, float32 x y z) ─────────────────────

def write_points_ply(path: Path, pts: np.ndarray) -> None:
    pts = np.ascontiguousarray(pts, dtype='<f4').reshape(-1, 3)
    header = ('ply\nformat binary_little_endian 1.0\n'
              f'element vertex {len(pts)}\n'
              'property float x\nproperty float y\nproperty float z\nend_header\n')
    with open(path, 'wb') as fh:
        fh.write(header.encode('ascii'))
        fh.write(pts.tobytes())


def read_points_ply(path: Path) -> np.ndarray:
    """Read x, y, z from a binary little-endian PLY written by write_points_ply or
    by tools that put x, y, z first with other float/uchar properties after them."""
    with open(path, 'rb') as fh:
        if fh.readline().strip() != b'ply':
            raise ValueError(f'{path}: not a PLY file')
        n, props, fmt = 0, [], None
        while True:
            line = fh.readline()
            if not line:
                raise ValueError(f'{path}: truncated header')
            tok = line.decode('ascii').split()
            if not tok:
                continue
            if tok[0] == 'format':
                fmt = tok[1]
            elif tok[0] == 'element' and tok[1] == 'vertex':
                n = int(tok[2])
            elif tok[0] == 'property':
                props.append((tok[2], tok[1]))
            elif tok[0] == 'end_header':
                break
        if fmt != 'binary_little_endian':
            raise ValueError(f'{path}: only binary_little_endian PLY is supported')
        sizes = {'float': '<f4', 'float32': '<f4', 'double': '<f8', 'uchar': 'u1',
                 'uint8': 'u1', 'int': '<i4', 'uint': '<u4', 'short': '<i2', 'ushort': '<u2'}
        dtype = np.dtype([(name, sizes[t]) for name, t in props])
        data = np.frombuffer(fh.read(n * dtype.itemsize), dtype=dtype, count=n)
    return np.stack([data['x'], data['y'], data['z']], axis=1).astype(np.float64)


def voxel_downsample(pts: np.ndarray, voxel: float) -> np.ndarray:
    """One point (the centroid) per occupied voxel."""
    if len(pts) == 0:
        return pts.reshape(0, 3)
    keys = np.floor(pts / voxel).astype(np.int64)
    _, inv, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    inv = inv.reshape(-1)
    sums = np.zeros((len(counts), 3))
    np.add.at(sums, inv, pts)
    return sums / counts[:, None]
