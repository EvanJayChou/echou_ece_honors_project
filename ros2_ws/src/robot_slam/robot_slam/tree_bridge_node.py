"""Join GLIM's TF tree to the robot's: publish map -> glim_map (docs/3dgs_design.md §4.3).

The robot tree (map -> odom -> base_link, from slam_toolbox + EKF) and GLIM's tree
(glim_map -> glim_odom -> glim_imu -> glim_lidar) both estimate where the robot is.
At GLIM's latest stamp t this node takes

    T_map_base(t)                                     robot tree
    T_glimmap_base(t) = T_glimmap_lidar(t) · T_lidar_base    GLIM tree + URDF
                                                      (glim_lidar is livox_frame)

and estimates T_map_glimmap = T_map_base(t) · T_glimmap_base(t)^-1. The two SLAM
systems drift differently, so the estimate is low-pass filtered (time constant
filter_tau_s) and published at publish_rate_hz.

planar (default true): keep only x, y, z and yaw. The robot tree is planar
(EKF two_d_mode), while GLIM's base_link carries the real chassis roll/pitch
(floor bumps, any URDF-vs-real LiDAR mount tilt). Both maps are gravity-aligned,
so that roll/pitch belongs to the robot, not to the offset between the maps;
leaving it in would tilt glim_map inside map. planar:=false keeps all 6 DoF.

glim_map has no parent otherwise, so this adds one edge and gives no frame a
second parent. The node refuses to publish if glim_map already has a parent.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener
import yaml


# ── Minimal SE(3) helpers (quaternions are x, y, z, w) ──────────────────────
def _quat_to_rot(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def _rot_to_quat(r):
    tr = np.trace(r)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [(r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s, 0.25 * s]
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2
        q = [0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s, (r[2, 1] - r[1, 2]) / s]
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2
        q = [(r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s, (r[0, 2] - r[2, 0]) / s]
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2
        q = [(r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s, (r[1, 0] - r[0, 1]) / s]
    q = np.array(q)
    return q / np.linalg.norm(q)


def _tf_to_mat(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    m = np.eye(4)
    m[:3, :3] = _quat_to_rot((q.x, q.y, q.z, q.w))
    m[:3, 3] = (t.x, t.y, t.z)
    return m


def _inv(m):
    out = np.eye(4)
    out[:3, :3] = m[:3, :3].T
    out[:3, 3] = -m[:3, :3].T @ m[:3, 3]
    return out


def _yaw(r):
    return math.atan2(r[1, 0], r[0, 0])


def _rot_z(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _slerp(q0, q1, a):
    d = float(np.dot(q0, q1))
    if d < 0.0:
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + a * (q1 - q0)
        return q / np.linalg.norm(q)
    th = math.acos(d)
    return (math.sin((1 - a) * th) * q0 + math.sin(a * th) * q1) / math.sin(th)


class TreeBridgeNode(Node):
    def __init__(self):
        super().__init__('tree_bridge')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('lidar_frame', 'livox_frame')      # URDF name of the LiDAR
        self.declare_parameter('glim_map_frame', 'glim_map')
        self.declare_parameter('glim_lidar_frame', 'glim_lidar')  # GLIM's name for the same LiDAR
        self.declare_parameter('publish_rate_hz', 10.0)
        # Low-pass time constant. Long enough to average out the two SLAM systems'
        # short-term disagreement (and the ~tens of ms stamp offset between the
        # Livox-stamped GLIM poses and the EKF while turning), short enough to
        # follow a loop closure in either system within a few seconds.
        self.declare_parameter('filter_tau_s', 5.0)
        self.declare_parameter('planar', True)
        # Outlier gate. slam_toolbox's map->odom can swing by tens of degrees for
        # several seconds when scan matching fails (measured 2026-11-23: +60/-45 deg
        # over 15 s), while GLIM and the EKF agree with the gyro. Samples further
        # than this from the estimate are ignored. If they stay outside the gate for
        # reacquire_s (a real loop closure moves one map for good), the filter
        # re-initializes from the new samples.
        self.declare_parameter('gate_xy_m', 0.5)
        self.declare_parameter('gate_yaw_deg', 10.0)
        self.declare_parameter('reacquire_s', 30.0)
        # Settling: the first init_samples samples use a short time constant and no
        # gate; nothing is published until they are in.
        self.declare_parameter('init_samples', 20)
        self.declare_parameter('init_tau_s', 0.5)
        # Warn when GLIM's tree hasn't advanced for this long (GLIM stalled or stopped);
        # the last estimate keeps being published so the trees stay joined.
        self.declare_parameter('stale_warn_s', 2.0)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.map_frame = p('map_frame')
        self.base_frame = p('base_frame')
        self.lidar_frame = p('lidar_frame')
        self.glim_map_frame = p('glim_map_frame')
        self.glim_lidar_frame = p('glim_lidar_frame')
        self.tau = float(p('filter_tau_s'))
        self.planar = bool(p('planar'))
        self.stale_warn_s = float(p('stale_warn_s'))
        self.gate_xy = float(p('gate_xy_m'))
        self.gate_yaw = float(p('gate_yaw_deg'))
        self.reacquire_s = float(p('reacquire_s'))
        self.init_samples = int(p('init_samples'))
        self.init_tau = float(p('init_tau_s'))

        self.buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)

        self.T_lidar_base = None       # static, from the URDF
        self.q = None                  # filtered rotation of T_map_glimmap (x, y, z, w)
        self.t = None                  # filtered translation
        self.last_glim_stamp = None    # rclpy Time of the last GLIM sample used
        self.last_update_wall = None
        self.parent_checked = False
        self.published_once = False    # after the first publish, re-inits keep publishing
        self.blocked = False
        self.n_init = 0                # samples taken since (re)initialization
        self.reject_since = None       # GLIM stamp of the first rejected sample in a run
        self.n_rejected = 0            # since the last report
        self.resid = []                # (xy m, yaw deg) residuals since the last report

        self.create_timer(1.0 / float(p('publish_rate_hz')), self._tick)
        self.create_timer(10.0, self._report)
        self.get_logger().info(
            f'tree_bridge: {self.map_frame} -> {self.glim_map_frame} from '
            f'{self.map_frame}->{self.base_frame} and {self.glim_map_frame}->{self.glim_lidar_frame} '
            f'({self.lidar_frame} == {self.glim_lidar_frame}); planar={self.planar}, tau={self.tau:.1f} s'
        )

    def _glim_map_parent(self):
        """Parent of glim_map in the current TF graph, or None."""
        try:
            frames = yaml.safe_load(self.buffer.all_frames_as_yaml()) or {}
        except Exception:  # noqa: BLE001 — empty buffer
            return None
        entry = frames.get(self.glim_map_frame)
        return entry.get('parent') if isinstance(entry, dict) else None

    def _measure(self):
        """One T_map_glimmap sample at GLIM's latest stamp, or None."""
        if self.T_lidar_base is None:
            try:
                self.T_lidar_base = _tf_to_mat(
                    self.buffer.lookup_transform(self.lidar_frame, self.base_frame, Time()))
            except TransformException:
                return None
        try:
            glim = self.buffer.lookup_transform(self.glim_map_frame, self.glim_lidar_frame, Time())
        except TransformException:
            return None
        stamp = Time.from_msg(glim.header.stamp)
        if self.last_glim_stamp is not None and stamp <= self.last_glim_stamp:
            return 'same'
        try:
            robot = self.buffer.lookup_transform(
                self.map_frame, self.base_frame, stamp, timeout=Duration(seconds=0.05))
        except TransformException as exc:
            self.get_logger().debug(f'robot pose at GLIM stamp unavailable: {exc}')
            return None
        T_glimmap_base = _tf_to_mat(glim) @ self.T_lidar_base
        T_map_base = _tf_to_mat(robot)
        T = T_map_base @ _inv(T_glimmap_base)
        if self.planar:
            # Yaw-only rotation, then the translation that maps GLIM's base
            # position exactly onto the robot tree's.
            R = _rot_z(_yaw(T[:3, :3]))
            t = T_map_base[:3, 3] - R @ T_glimmap_base[:3, 3]
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = R, t
        return stamp, T

    def _tick(self):
        if self.blocked:
            return
        if not self.parent_checked:
            parent = self._glim_map_parent()
            if parent not in (None, self.map_frame):
                self.get_logger().error(
                    f'{self.glim_map_frame} already has parent "{parent}"; not publishing '
                    f'(would give it two parents)')
                self.blocked = True
                return

        m = self._measure()
        now = self.get_clock().now()
        if isinstance(m, tuple):
            stamp, T = m
            self._update(stamp, T)
            self.last_glim_stamp = stamp
            self.last_update_wall = now
        elif self.last_update_wall is not None:
            age = (now - self.last_update_wall).nanoseconds * 1e-9
            if age > self.stale_warn_s:
                self.get_logger().warning(
                    f'no new GLIM pose for {age:.1f} s; holding the last {self.map_frame} -> '
                    f'{self.glim_map_frame}', throttle_duration_sec=10.0)

        if not self.published_once and (self.q is None or self.n_init < self.init_samples):
            self.get_logger().info(
                f'waiting for {self.map_frame}->{self.base_frame}, '
                f'{self.glim_map_frame}->{self.glim_lidar_frame} and '
                f'{self.lidar_frame}->{self.base_frame}', throttle_duration_sec=10.0)
            return
        msg = TransformStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.map_frame
        msg.child_frame_id = self.glim_map_frame
        msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = (
            float(v) for v in self.t)
        (msg.transform.rotation.x, msg.transform.rotation.y,
         msg.transform.rotation.z, msg.transform.rotation.w) = (float(v) for v in self.q)
        self.broadcaster.sendTransform(msg)
        self.published_once = True
        self.parent_checked = True   # glim_map's parent is now map; no need to re-check

    def _update(self, stamp, T):
        q_meas, t_meas = _rot_to_quat(T[:3, :3]), T[:3, 3].copy()
        if self.q is None:
            self.q, self.t, self.n_init, self.reject_since = q_meas, t_meas, 1, None
            return
        R_est = _quat_to_rot(self.q)
        dyaw = math.degrees(math.atan2(math.sin(_yaw(T[:3, :3]) - _yaw(R_est)),
                                       math.cos(_yaw(T[:3, :3]) - _yaw(R_est))))
        dxy = float(np.linalg.norm(t_meas[:2] - self.t[:2]))
        settling = self.n_init < self.init_samples
        if not settling and (dxy > self.gate_xy or abs(dyaw) > self.gate_yaw):
            self.n_rejected += 1
            if self.reject_since is None:
                self.reject_since = stamp
            elif (stamp - self.reject_since).nanoseconds * 1e-9 > self.reacquire_s:
                self.get_logger().warning(
                    f'maps disagreed with the estimate for {self.reacquire_s:.0f} s '
                    f'(now {dxy:.2f} m, {dyaw:+.1f} deg); re-initializing')
                self.q = None
                self._update(stamp, T)
            return
        self.reject_since = None
        self.resid.append((dxy, abs(dyaw)))
        dt = (stamp - self.last_glim_stamp).nanoseconds * 1e-9
        tau = self.init_tau if settling else self.tau
        a = 1.0 - math.exp(-max(dt, 0.0) / tau) if tau > 0 else 1.0
        self.q = _slerp(self.q, q_meas, a)
        self.t = self.t + a * (t_meas - self.t)
        self.n_init += 1
        if self.n_init == self.init_samples:
            R = _quat_to_rot(self.q)
            self.get_logger().info(
                f'estimate settled, publishing {self.map_frame}->{self.glim_map_frame}: '
                f'xyz=({self.t[0]:.2f}, {self.t[1]:.2f}, {self.t[2]:.2f}) yaw={math.degrees(_yaw(R)):.1f} deg')

    def _report(self):
        if self.q is None:
            return
        R = _quat_to_rot(self.q)
        roll = math.degrees(math.atan2(R[2, 1], R[2, 2]))
        pitch = math.degrees(-math.asin(max(-1.0, min(1.0, R[2, 0]))))
        msg = (f'{self.map_frame}->{self.glim_map_frame}: xyz=({self.t[0]:.3f}, {self.t[1]:.3f}, '
               f'{self.t[2]:.3f}) yaw={math.degrees(_yaw(R)):.2f} deg')
        if not self.planar:
            msg += f' roll={roll:.2f} pitch={pitch:.2f} deg'
        if self.resid:
            xy = [r[0] for r in self.resid]
            yw = [r[1] for r in self.resid]
            msg += (f' | last 10 s: {len(self.resid)} used, {self.n_rejected} gated, residual xy mean {np.mean(xy):.3f} '
                    f'max {np.max(xy):.3f} m, yaw mean {np.mean(yw):.2f} max {np.max(yw):.2f} deg')
            self.resid = []
        elif self.n_rejected:
            msg += f' | last 10 s: 0 used, {self.n_rejected} gated'
        self.n_rejected = 0
        self.get_logger().info(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TreeBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
