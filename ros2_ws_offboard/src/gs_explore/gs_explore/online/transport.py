"""Transport interface between the planning session and the robot.

A cycle is: the transport blocks until the robot is ready for a new goal (stop-and-go),
hands over every keyframe since the last cycle plus the robot pose, and receives the
Decision. Implementations: ReplayTransport here (recorded runs), RosTransport in
gs_explore/ros/explorer_node.py (live, on the Jetson).
"""

from __future__ import annotations

import json
from abc import ABC, abstractmethod
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np

from gs_explore.core.runpkg import Intrinsics, RunPackage
from gs_explore.core.viewpoints import base_from_camera


@dataclass
class ObservedFrame:
    stamp_ns: int
    rgb: np.ndarray            # uint8 (H, W, 3) RGB, full resolution
    depth_m: np.ndarray        # float32 (H, W) meters
    T_world_cam: np.ndarray
    intrinsics: Intrinsics


@dataclass
class CycleInput:
    frames: List[ObservedFrame]
    T_world_base: np.ndarray   # robot pose now, in the map's world frame
    stamp_ns: int
    elapsed_s: float           # since exploration start (mission clock)


@dataclass
class Decision:
    cycle: int
    stamp_ns: int
    goal: Optional[Tuple[float, float, float]]   # (x, y, yaw) of the base; None = no goal
    reason: str                                  # 'goal' | 'done' | 'no_candidates' | 'budget'
    method: str = 'gaussmi'                      # uncertainty backend: gaussmi | proxy
    score: float = float('nan')
    runner_up_score: float = float('nan')
    num_candidates: int = 0
    done_fraction: float = 0.0
    done_fraction_smoothed: float = 0.0
    num_gaussians: int = 0                       # Gaussians (gaussmi) or voxels (proxy)
    num_keyframes: int = 0
    newest_keyframe_stamp_ns: int = 0
    timings_s: dict = field(default_factory=dict)
    train: dict = field(default_factory=dict)
    # [x, y, yaw, path_m, info, score, proxy_info]; world frame; proxy_info NaN if not logged
    candidates: list = field(default_factory=list)

    def to_json(self) -> str:
        return json.dumps(asdict(self), allow_nan=True)


class Transport(ABC):
    @abstractmethod
    def next_cycle(self) -> Optional[CycleInput]:
        """Block until the next planning cycle; None when the session should end."""

    @abstractmethod
    def publish(self, decision: Decision) -> None:
        """Deliver a decision (goal or stop) to the robot and log it."""

    def close(self) -> None:
        pass


class ReplayTransport(Transport):
    """Replays an exported run open-loop: every `cycle_period_s` of recorded time is one
    cycle. The robot doesn't follow the decisions, so this answers "which goal would the
    planner pick at this point of a real run", which is what it's for."""

    def __init__(self, run: RunPackage, cycle_period_s: float, log_path: Optional[Path] = None):
        self.run = run
        self.period_ns = int(cycle_period_s * 1e9)
        stamps = run.stamps_ns()
        if len(stamps) == 0:
            raise ValueError('run package has no frames')
        self.t0 = int(run.manifest.get('exploration_start_ns') or stamps[0])
        self._stamps = stamps
        self._next = 0
        self._boundary = self.t0 + self.period_ns
        self._log = open(log_path, 'w') if log_path else None

    def next_cycle(self) -> Optional[CycleInput]:
        if self._next >= len(self._stamps):
            return None
        # Skip whole empty periods (e.g. the rover was idle), then take one period.
        if self._stamps[self._next] >= self._boundary:
            skip = (self._stamps[self._next] - self._boundary) // self.period_ns + 1
            self._boundary += skip * self.period_ns
        idx = []
        while self._next < len(self._stamps) and self._stamps[self._next] < self._boundary:
            idx.append(self._next)
            self._next += 1
        self._boundary += self.period_ns
        frames = [ObservedFrame(self.run.frames[i].stamp_ns, self.run.load_rgb(i),
                                self.run.load_depth_m(i), self.run.frames[i].T_world_cam,
                                self.run.intrinsics) for i in idx]
        last = frames[-1]
        return CycleInput(frames=frames,
                          T_world_base=base_from_camera(last.T_world_cam, self.run.T_base_cam),
                          stamp_ns=last.stamp_ns, elapsed_s=(last.stamp_ns - self.t0) / 1e9)

    def publish(self, decision: Decision) -> None:
        if self._log:
            self._log.write(decision.to_json() + '\n')
            self._log.flush()

    def close(self) -> None:
        if self._log:
            self._log.close()
