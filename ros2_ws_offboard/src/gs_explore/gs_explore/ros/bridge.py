"""ROS-free pieces of the onboard node, testable without ROS (design §4.2).

  image_to_numpy   sensor_msgs/Image -> ndarray (duck-typed: any object with the fields)
  FrameAssembler   pairs /keyframe/{color,depth,camera_info,pose} by their shared stamp
  CycleGate        when the next planning cycle may run (stop-and-go, or shadow period)
"""

from __future__ import annotations

import threading
import time
from collections import OrderedDict
from typing import Callable, List, Optional

import numpy as np

from gs_explore.core.runpkg import Intrinsics
from gs_explore.online.transport import ObservedFrame


def stamp_to_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def image_to_numpy(msg, depth_scale: float = 0.001) -> np.ndarray:
    """rgb8/bgr8 -> uint8 (H, W, 3) RGB; 16UC1 (mm) / 32FC1 (m) -> float32 (H, W) meters."""
    enc = msg.encoding.lower()
    h, w, step = int(msg.height), int(msg.width), int(msg.step)
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if enc in ('rgb8', 'bgr8'):
        img = buf.reshape(h, step)[:, :w * 3].reshape(h, w, 3)
        return np.ascontiguousarray(img if enc == 'rgb8' else img[:, :, ::-1])
    if enc in ('16uc1', 'mono16'):
        dt = np.dtype('>u2' if msg.is_bigendian else '<u2')
        raw = buf.view(dt).reshape(h, step // 2)[:, :w]
        return raw.astype(np.float32) * depth_scale
    if enc == '32fc1':
        dt = np.dtype('>f4' if msg.is_bigendian else '<f4')
        d = buf.view(dt).reshape(h, step // 4)[:, :w].astype(np.float32)
        return np.where(np.isfinite(d), d, 0.0).astype(np.float32)
    raise ValueError(f'unsupported image encoding {msg.encoding!r}')


def intrinsics_from_camera_info(msg) -> Intrinsics:
    K = list(msg.k)
    return Intrinsics(int(msg.width), int(msg.height), float(K[0]), float(K[4]), float(K[2]),
                      float(K[5]))


def pose_to_matrix(pose) -> np.ndarray:
    from gs_explore.core.geometry import make_pose
    p, q = pose.position, pose.orientation
    return make_pose(np.array([p.x, p.y, p.z]), np.array([q.x, q.y, q.z, q.w]))


class FrameAssembler:
    """Collects the four keyframe topics; a frame is complete when all four share a stamp
    (keyframe_bridge publishes them with the image's capture stamp). Incomplete stamps
    older than `max_pending` newer ones are dropped."""

    PARTS = ('color', 'depth', 'info', 'pose')

    def __init__(self, depth_scale: float, max_pending: int = 16):
        self.depth_scale = depth_scale
        self.max_pending = max_pending
        self._pending: 'OrderedDict[int, dict]' = OrderedDict()
        self._ready: List[ObservedFrame] = []
        self._lock = threading.Lock()
        self.dropped = 0

    def add(self, part: str, stamp_ns: int, value) -> None:
        assert part in self.PARTS
        with self._lock:
            entry = self._pending.setdefault(stamp_ns, {})
            entry[part] = value
            if len(entry) == len(self.PARTS):
                del self._pending[stamp_ns]
                self._ready.append(self._build(stamp_ns, entry))
            while len(self._pending) > self.max_pending:
                self._pending.popitem(last=False)
                self.dropped += 1

    def _build(self, stamp_ns: int, e: dict) -> ObservedFrame:
        rgb = image_to_numpy(e['color'], self.depth_scale) if not isinstance(e['color'], np.ndarray) else e['color']
        depth = image_to_numpy(e['depth'], self.depth_scale) if not isinstance(e['depth'], np.ndarray) else e['depth']
        intr = e['info'] if isinstance(e['info'], Intrinsics) else intrinsics_from_camera_info(e['info'])
        T = e['pose'] if isinstance(e['pose'], np.ndarray) else pose_to_matrix(e['pose'])
        if rgb.shape[:2] != depth.shape or rgb.shape[:2] != (intr.height, intr.width):
            raise ValueError(f'keyframe {stamp_ns}: color {rgb.shape[:2]}, depth {depth.shape}, '
                             f'camera_info {intr.height}x{intr.width} disagree')
        return ObservedFrame(stamp_ns, rgb, depth, T, intr)

    def drain(self) -> List[ObservedFrame]:
        with self._lock:
            out, self._ready = self._ready, []
        return sorted(out, key=lambda f: f.stamp_ns)


class CycleGate:
    """Decides when PlanningSession may run its next cycle.

    Stop-and-go (publish_goals): after `start`, immediately; after that, only once the
    last goal finished (arrived, failed, cancelled) and `settle_s` has passed, so the
    keyframes from the end of the drive (GLIM-posed with some delay) are in.
    Shadow (publish_goals false; another explorer drives): every `shadow_period_s`.
    `end` (operator or mission) wakes any waiter and makes wait_ready return False.
    """

    def __init__(self, publish_goals: bool, settle_s: float, shadow_period_s: float,
                 clock: Callable[[], float] = time.monotonic):
        self.publish_goals = publish_goals
        self.settle_s = settle_s
        self.shadow_period_s = shadow_period_s
        self.clock = clock
        self._cv = threading.Condition()
        self.started_at: Optional[float] = None
        self.ended = False
        self.navigating = False
        self._ready_at: Optional[float] = None
        self.last_outcome: Optional[str] = None

    def start(self) -> None:
        with self._cv:
            if self.started_at is None and not self.ended:
                self.started_at = self.clock()
                self._ready_at = self.started_at
                self._cv.notify_all()

    def end(self) -> None:
        with self._cv:
            self.ended = True
            self._cv.notify_all()

    def goal_sent(self) -> None:
        with self._cv:
            self.navigating = True
            self._ready_at = None

    def goal_finished(self, outcome: str) -> None:
        with self._cv:
            self.navigating = False
            self.last_outcome = outcome
            self._ready_at = self.clock() + self.settle_s
            self._cv.notify_all()

    def cycle_started(self) -> None:
        """Called when a cycle begins; schedules the next one (shadow, or no goal sent)."""
        with self._cv:
            now = self.clock()
            if not self.publish_goals:
                self._ready_at = now + self.shadow_period_s
            elif not self.navigating:
                # A cycle that ends without a goal may retry after settle_s.
                self._ready_at = now + self.settle_s

    def elapsed_s(self) -> float:
        return 0.0 if self.started_at is None else self.clock() - self.started_at

    def wait_ready(self, poll_s: float = 0.2) -> bool:
        """Block until a cycle may run (True) or the mission ended (False)."""
        with self._cv:
            while True:
                if self.ended:
                    return False
                if self.started_at is not None and not self.navigating and \
                        self._ready_at is not None and self.clock() >= self._ready_at:
                    return True
                self._cv.wait(timeout=poll_s)
