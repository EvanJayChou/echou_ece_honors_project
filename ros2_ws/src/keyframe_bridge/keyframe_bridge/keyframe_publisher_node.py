"""Select posed RGB-D keyframes on the rover and stream them to the off-board 3DGS mapper.

Inputs (oakd_publisher, one capture stamp shared by all three):
    /oakd/color/image_raw, /oakd/depth/image_raw (aligned to color), /oakd/color/camera_info

Outputs (best-effort, all with the keyframe's capture stamp, docs/3dgs_design.md §4.1):
    /keyframe/color, /keyframe/depth, /keyframe/camera_info, /keyframe/pose

Pose source (pose_source parameter):
    glim (default)  T_glimmap_cam(t) = T_glimmap_lidar(t) · T_lidar_cam, frame glim_map.
                    T_glimmap_lidar from GLIM's TF tree, T_lidar_cam from /tf_static
                    (livox_frame -> base_link -> oakd_link -> oakd_camera_optical_frame).
                    GLIM's tree is separate from the robot tree, so the two are composed
                    here rather than looked up as one chain. Design rule 1: GLIM 6-DoF.
    map             map -> camera_frame through the robot tree (slam_toolbox + planar EKF);
                    the pre-GLIM behaviour, kept for comparison.

GLIM publishes a pose only after it has processed the scan, so the pose at an image's
capture stamp usually isn't available yet when the image arrives. Frame triples wait in
a short queue until it is (or give up after max_pose_wait_s) instead of being dropped.
"""
import collections
import math

import message_filters
import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformException

# Best-effort, shallow-queue QoS: a dropped or stale keyframe should never
# block or back up the low-latency control topics sharing the DDS link.
_KEYFRAME_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=2,
    durability=QoSDurabilityPolicy.VOLATILE,
)


def _tf_to_mat(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    m = np.eye(4)
    m[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    m[:3, 3] = (t.x, t.y, t.z)
    return m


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


class KeyframePublisherNode(Node):
    """Selects and republishes posed RGB-D keyframes for off-board 3DGS mapping."""

    def __init__(self):
        super().__init__('keyframe_publisher_node')

        self.declare_parameter('pose_source', 'glim')            # glim | map
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('glim_map_frame', 'glim_map')
        self.declare_parameter('glim_lidar_frame', 'glim_lidar')  # GLIM's name for the LiDAR
        self.declare_parameter('lidar_frame', 'livox_frame')      # URDF name of the same LiDAR
        self.declare_parameter('camera_frame', 'oakd_camera_optical_frame')
        self.declare_parameter('min_translation_m', 0.15)
        self.declare_parameter('min_rotation_rad', 0.20)
        # How long a frame may wait for its pose after it arrives before it is
        # dropped. Measured on the rover (2026-11-23): OAK-D frames arrive ~280 ms
        # after capture and GLIM's pose ~115 ms after its scan, so the pose is
        # usually ready already; this covers GLIM hiccups.
        self.declare_parameter('max_pose_wait_s', 0.5)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.pose_source = str(p('pose_source')).lower()
        if self.pose_source not in ('glim', 'map'):
            raise ValueError(f"pose_source must be 'glim' or 'map', got '{self.pose_source}'")
        self.map_frame = p('map_frame')
        self.glim_map_frame = p('glim_map_frame')
        self.glim_lidar_frame = p('glim_lidar_frame')
        self.lidar_frame = p('lidar_frame')
        self.camera_frame = p('camera_frame')
        self.min_translation_m = float(p('min_translation_m'))
        self.min_rotation_rad = float(p('min_rotation_rad'))
        self.max_wait_ns = int(float(p('max_pose_wait_s')) * 1e9)
        self.world_frame = self.glim_map_frame if self.pose_source == 'glim' else self.map_frame

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.color_pub = self.create_publisher(Image, '/keyframe/color', _KEYFRAME_QOS)
        self.depth_pub = self.create_publisher(Image, '/keyframe/depth', _KEYFRAME_QOS)
        self.info_pub = self.create_publisher(CameraInfo, '/keyframe/camera_info', _KEYFRAME_QOS)
        self.pose_pub = self.create_publisher(PoseStamped, '/keyframe/pose', _KEYFRAME_QOS)

        self._T_lidar_cam = None
        self._last_T = None
        self._pending = collections.deque()
        self._stats = collections.Counter()

        # oakd_publisher stamps color, depth and both camera_infos with the same
        # capture time, so an exact-time sync is enough.
        subs = [
            message_filters.Subscriber(self, Image, '/oakd/color/image_raw'),
            message_filters.Subscriber(self, Image, '/oakd/depth/image_raw'),
            message_filters.Subscriber(self, CameraInfo, '/oakd/color/camera_info'),
        ]
        self._sync = message_filters.TimeSynchronizer(subs, 10)
        self._sync.registerCallback(self._on_frames)

        self.create_timer(0.02, self._drain)
        self.create_timer(10.0, self._report)
        self.get_logger().info(
            f'pose_source={self.pose_source}: keyframe poses in {self.world_frame} '
            + (f'= {self.glim_map_frame}->{self.glim_lidar_frame} · '
               f'{self.lidar_frame}->{self.camera_frame}' if self.pose_source == 'glim'
               else f'= {self.map_frame}->{self.camera_frame}'))

    def _on_frames(self, color_msg, depth_msg, info_msg):
        self._stats['frames'] += 1
        arrival_ns = self.get_clock().now().nanoseconds
        self._stats['latency_ms'] += (arrival_ns - Time.from_msg(color_msg.header.stamp).nanoseconds) / 1e6
        self._pending.append((color_msg, depth_msg, info_msg, arrival_ns))
        # Keep the queue short; at 10 Hz and 0.5 s wait it never needs more than ~6.
        while len(self._pending) > 20:
            self._pending.popleft()
            self._stats['dropped_queue'] += 1

    def _camera_pose(self, stamp):
        """T_world_cam at stamp, None if not available yet, or raise if it never will be."""
        if self.pose_source == 'map':
            if not self.tf_buffer.can_transform(self.map_frame, self.camera_frame, stamp):
                return None
            return _tf_to_mat(self.tf_buffer.lookup_transform(self.map_frame, self.camera_frame, stamp))
        if self._T_lidar_cam is None:
            try:
                self._T_lidar_cam = _tf_to_mat(
                    self.tf_buffer.lookup_transform(self.lidar_frame, self.camera_frame, Time()))
                t = self._T_lidar_cam[:3, 3]
                self.get_logger().info(
                    f'T_lidar_cam ({self.lidar_frame} -> {self.camera_frame}) from /tf_static: '
                    f't=({t[0]:.3f}, {t[1]:.3f}, {t[2]:.3f}) m')
            except TransformException:
                return None
        if not self.tf_buffer.can_transform(self.glim_map_frame, self.glim_lidar_frame, stamp):
            return None
        T = _tf_to_mat(self.tf_buffer.lookup_transform(self.glim_map_frame, self.glim_lidar_frame, stamp))
        return T @ self._T_lidar_cam

    def _drain(self):
        now_ns = self.get_clock().now().nanoseconds
        while self._pending:
            color_msg, depth_msg, info_msg, arrival_ns = self._pending[0]
            stamp = Time.from_msg(color_msg.header.stamp)
            try:
                T = self._camera_pose(stamp)
            except TransformException:
                T = None
            if T is None:
                if now_ns - arrival_ns > self.max_wait_ns:
                    self._pending.popleft()
                    self._stats['no_pose'] += 1
                    continue
                return   # oldest frame still waiting; later ones would wait too
            self._pending.popleft()
            self._stats['posed'] += 1
            self._stats['pose_wait_ms'] += (now_ns - arrival_ns) / 1e6
            if self._is_new_keyframe(T):
                self._last_T = T
                self._publish(color_msg, depth_msg, info_msg, T)

    def _publish(self, color_msg, depth_msg, info_msg, T):
        q = _rot_to_quat(T[:3, :3])
        pose = PoseStamped()
        pose.header.stamp = color_msg.header.stamp
        pose.header.frame_id = self.world_frame
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (float(v) for v in T[:3, 3])
        (pose.pose.orientation.x, pose.pose.orientation.y,
         pose.pose.orientation.z, pose.pose.orientation.w) = (float(v) for v in q)
        info_msg.header = color_msg.header   # already identical; make it explicit
        self.color_pub.publish(color_msg)
        self.depth_pub.publish(depth_msg)
        self.info_pub.publish(info_msg)
        self.pose_pub.publish(pose)
        self._stats['keyframes'] += 1

    def _is_new_keyframe(self, T) -> bool:
        if self._last_T is None:
            return True
        translation = float(np.linalg.norm(T[:3, 3] - self._last_T[:3, 3]))
        R = self._last_T[:3, :3].T @ T[:3, :3]
        rotation = math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0)))
        return translation >= self.min_translation_m or rotation >= self.min_rotation_rad

    def _report(self):
        s = self._stats
        wait = s['pose_wait_ms'] / s['posed'] if s['posed'] else float('nan')
        lat = s['latency_ms'] / s['frames'] if s['frames'] else float('nan')
        self.get_logger().info(
            f"last 10 s: {s['frames']} frames (mean capture->arrival {lat:.0f} ms), "
            f"{s['posed']} posed (mean wait for pose {wait:.0f} ms), "
            f"{s['keyframes']} keyframes, {s['no_pose']} dropped without pose, "
            f"{s['dropped_queue']} dropped (queue full)")
        if s['frames'] and not s['posed']:
            self.get_logger().warning(
                f'no poses: is {"GLIM" if self.pose_source == "glim" else "the robot tree"} running? '
                f'(waiting on {self.world_frame})')
        self._stats = collections.Counter()


def main(args=None):
    rclpy.init(args=args)
    node = KeyframePublisherNode()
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
