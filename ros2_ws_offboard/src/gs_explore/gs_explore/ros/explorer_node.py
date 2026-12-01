"""Onboard next-best-view explorer: PlanningSession closed over ROS 2 on the Jetson (design §4).

    /keyframe/{color,depth,camera_info,pose}  (keyframe_bridge, GLIM poses in glim_map)
        -> PlanningSession (uncertainty.method: gaussmi = small live splat + GauSS-MI,
                            proxy = per-voxel view counts, no GPU)
        -> NavigateToPose goal in `map` (Nav2), one stop-and-go cycle per goal

Like frontier_explorer, it waits for "start" on /mission/control (or auto_start), reports
on /mission/state, and stops on "end". Every cycle's Decision (all candidates with their
scores) goes out as JSON on /gs_explore/cycle, so the run's bag holds the full decision
log; `gs-explore export` copies it into the run package and `proxy-eval` reads it.

With planner.publish_goals false (frontier arm) it only scores and logs, every
online.shadow_period_s, while frontier_explorer drives.

Run (rover image for proxy configs; rover-splat image for gaussmi; scripts/nbv_explore.sh):
    python -m gs_explore.ros.explorer_node --config <onboard.yaml> [--out DIR] [--auto-start] [--shadow]
"""

from __future__ import annotations

import argparse
import logging
import sys
import threading
import time
from pathlib import Path
from typing import Optional

import numpy as np
import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from gs_explore.core.config import Config, load_config
from gs_explore.core.geometry import make_pose, planar_pose, rotmat_to_quat, yaw_from_rotmat
from gs_explore.online.session import PlanningSession
from gs_explore.online.transport import CycleInput, Decision, Transport
from gs_explore.ros.bridge import CycleGate, FrameAssembler, stamp_to_ns

_KEYFRAME_QOS = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                           history=QoSHistoryPolicy.KEEP_LAST, depth=10)
_STATUS = {GoalStatus.STATUS_SUCCEEDED: 'arrived', GoalStatus.STATUS_ABORTED: 'failed',
           GoalStatus.STATUS_CANCELED: 'canceled'}


def _tf_matrix(tf) -> np.ndarray:
    t, q = tf.transform.translation, tf.transform.rotation
    return make_pose(np.array([t.x, t.y, t.z]), np.array([q.x, q.y, q.z, q.w]))


class ExplorerNode(Node):
    def __init__(self, cfg: Config, auto_start: bool):
        super().__init__('gs_explorer')
        self.cfg = cfg
        r = cfg.ros
        self.cb = ReentrantCallbackGroup()
        self.frames = FrameAssembler(cfg.camera.depth_scale)
        on = cfg.online
        self.gate = CycleGate(cfg.planner.publish_goals, on.settle_s, on.shadow_period_s)
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=30))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self, spin_thread=False)

        for topic, part, typ in ((r.keyframe_color, 'color', Image), (r.keyframe_depth, 'depth', Image),
                                 (r.keyframe_camera_info, 'info', CameraInfo),
                                 (r.keyframe_pose, 'pose', PoseStamped)):
            self.create_subscription(typ, topic, self._make_cb(part), _KEYFRAME_QOS,
                                     callback_group=self.cb)
        self.create_subscription(String, r.mission_topic, self._mission_cb, 10, callback_group=self.cb)
        self.state_pub = self.create_publisher(String, r.state_topic, 10)
        self.mission_pub = self.create_publisher(String, r.mission_topic, 10)
        self.cycle_pub = self.create_publisher(String, r.cycle_topic, 10)
        self.goal_pub = self.create_publisher(PoseStamped, r.goal_topic, 10)
        self.nav = ActionClient(self, NavigateToPose, r.nav_action, callback_group=self.cb)
        self._goal_handle = None
        self._goal_sent_at: Optional[float] = None
        self._lock = threading.Lock()
        self.create_timer(1.0, self._watchdog, callback_group=self.cb)
        self._warned_frame = False
        self.set_state('waiting_for_start')
        if auto_start:
            self.gate.start()
            self.set_state('exploring')

    # ── inputs ──
    def _make_cb(self, part: str):
        def cb(msg):
            if part == 'pose' and msg.header.frame_id != self.cfg.ros.world_frame and not self._warned_frame:
                self._warned_frame = True
                self.get_logger().warn(f'keyframe poses are in {msg.header.frame_id!r}, expected '
                                       f'{self.cfg.ros.world_frame!r} (keyframe_bridge pose_source:=glim)')
            value = msg.pose if part == 'pose' else msg
            try:
                self.frames.add(part, stamp_to_ns(msg.header.stamp), value)
            except ValueError as exc:
                self.get_logger().error(str(exc))
        return cb

    def _mission_cb(self, msg: String) -> None:
        cmd = msg.data.strip().lower()
        if cmd == 'start' and self.gate.started_at is None:
            self.get_logger().info('mission start')
            self.gate.start()
            self.set_state('exploring')
        elif cmd == 'end' and not self.gate.ended:
            self.get_logger().info('mission end')
            self.gate.end()
            self.cancel_goal()

    def set_state(self, state: str) -> None:
        self.state_pub.publish(String(data=state))

    # ── TF ──
    def lookup(self, target: str, source: str, timeout_s: float = 2.0) -> np.ndarray:
        tf = self.tf_buffer.lookup_transform(target, source, Time(), timeout=Duration(seconds=timeout_s))
        return _tf_matrix(tf)

    # ── goals ──
    def send_goal(self, d: Decision) -> bool:
        r = self.cfg.ros
        x, y, yaw = d.goal
        try:
            T_world_base = self.lookup(r.world_frame, r.base_frame)
            T_nav_world = self.lookup(r.nav_frame, r.world_frame)
        except tf2_ros.TransformException as exc:
            self.get_logger().error(f'cannot place goal: {exc}')
            return False
        T_goal = T_nav_world @ planar_pose(x, y, float(T_world_base[2, 3]), yaw)
        nav_yaw = yaw_from_rotmat(T_goal[:3, :3])
        q = rotmat_to_quat(planar_pose(0, 0, 0, nav_yaw)[:3, :3])
        ps = PoseStamped()
        ps.header.frame_id = r.nav_frame
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = float(T_goal[0, 3]), float(T_goal[1, 3])
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = \
            (float(v) for v in q)
        self.goal_pub.publish(ps)
        if not self.nav.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(f'Nav2 action {r.nav_action} not available')
            return False
        goal = NavigateToPose.Goal()
        goal.pose = ps
        self.gate.goal_sent()
        self._goal_sent_at = time.monotonic()
        fut = self.nav.send_goal_async(goal)
        fut.add_done_callback(self._goal_response)
        self.get_logger().info(f'cycle {d.cycle}: goal ({ps.pose.position.x:.2f}, '
                               f'{ps.pose.position.y:.2f}) in {r.nav_frame}, score {d.score:.4f}')
        return True

    def _goal_response(self, fut) -> None:
        handle = fut.result()
        if handle is None or not handle.accepted:
            self.get_logger().warn('goal rejected by Nav2')
            self._finish('rejected')
            return
        with self._lock:
            self._goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f: self._finish(_STATUS.get(f.result().status, f'status_{f.result().status}')))

    def _finish(self, outcome: str) -> None:
        with self._lock:
            self._goal_handle = None
            self._goal_sent_at = None
        self.get_logger().info(f'goal {outcome}')
        self.gate.goal_finished(outcome)

    def cancel_goal(self) -> None:
        with self._lock:
            h = self._goal_handle
        if h is not None:
            h.cancel_goal_async()

    def _watchdog(self) -> None:
        t = self._goal_sent_at
        if t is not None and time.monotonic() - t > self.cfg.online.goal_timeout_s:
            self.get_logger().warn('goal timed out; canceling')
            self._goal_sent_at = None
            self.cancel_goal()


class RosTransport(Transport):
    def __init__(self, node: ExplorerNode, log_path: Optional[Path]):
        self.node = node
        self.T_base_cam: Optional[np.ndarray] = None
        self._log = open(log_path, 'a') if log_path else None

    def next_cycle(self) -> Optional[CycleInput]:
        n, r = self.node, self.node.cfg.ros
        while True:
            if not n.gate.wait_ready():
                return None
            n.gate.cycle_started()
            try:
                T_world_base = n.lookup(r.world_frame, r.base_frame)
            except tf2_ros.TransformException as exc:
                n.get_logger().warn(f'no robot pose in {r.world_frame} yet ({exc}); retrying')
                continue
            frames = n.frames.drain()
            stamp = frames[-1].stamp_ns if frames else n.get_clock().now().nanoseconds
            return CycleInput(frames=frames, T_world_base=T_world_base, stamp_ns=stamp,
                              elapsed_s=n.gate.elapsed_s())

    def publish(self, d: Decision) -> None:
        n = self.node
        text = d.to_json()
        n.cycle_pub.publish(String(data=text))
        if self._log:
            self._log.write(text + '\n')
            self._log.flush()
        n.get_logger().info(f'cycle {d.cycle} [{d.method}] {d.reason}: {d.num_candidates} candidates, '
                            f'reliable {d.done_fraction_smoothed:.2f}, elements {d.num_gaussians}, '
                            f'{d.timings_s.get("total", 0):.1f} s')
        if d.goal is not None and n.cfg.planner.publish_goals and not n.gate.ended:
            n.send_goal(d)

    def close(self) -> None:
        n = self.node
        if not n.gate.ended:
            n.gate.end()
            n.cancel_goal()
            if n.cfg.planner.publish_goals:
                n.mission_pub.publish(String(data='end'))     # marks the end in the bag
        n.set_state('complete')
        if self._log:
            self._log.close()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', required=True, help='onboard.yaml or onboard_proxy.yaml')
    ap.add_argument('--out', default=None, help='directory for snapshots and decisions.jsonl')
    ap.add_argument('--auto-start', action='store_true')
    ap.add_argument('--shadow', action='store_true',
                    help='score and log only (planner.publish_goals false), e.g. while frontier_explorer drives')
    args, ros_args = ap.parse_known_args(argv)
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(name)s: %(message)s')
    cfg = load_config(args.config, expect_mode='online')
    if cfg.ros is None or cfg.online is None:
        logging.error('%s needs ros: and online: sections', args.config)
        return 2
    if args.shadow:
        cfg.planner.publish_goals = False

    generator = None
    if cfg.uncertainty.method == 'gaussmi':
        from gs_explore.core.determinism import seed_everything
        generator = seed_everything(cfg.seed, cfg.train.deterministic)

    rclpy.init(args=ros_args)
    node = ExplorerNode(cfg, args.auto_start)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    out = Path(args.out) if args.out else None
    if out:
        out.mkdir(parents=True, exist_ok=True)
    rc = 0
    try:
        r = cfg.ros
        while True:     # the camera mount from /tf_static (robot_state_publisher)
            try:
                T_base_cam = node.lookup(r.base_frame, r.camera_frame, timeout_s=5.0)
                break
            except tf2_ros.TransformException:
                node.get_logger().warn(f'waiting for TF {r.base_frame} -> {r.camera_frame}')
        node.get_logger().info(f'uncertainty: {cfg.uncertainty.method}; config {cfg.source_path} '
                               f'(sha256 {cfg.sha256[:12]}); publish_goals {cfg.planner.publish_goals}')
        session = PlanningSession(cfg, T_base_cam, out_dir=out, generator=generator)
        transport = RosTransport(node, out / 'decisions.jsonl' if out else None)
        session.run(transport)
    except KeyboardInterrupt:
        node.cancel_goal()
    except Exception:  # noqa: BLE001
        node.get_logger().error('explorer failed; canceling any goal')
        logging.exception('explorer failed')
        node.cancel_goal()
        rc = 1
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
