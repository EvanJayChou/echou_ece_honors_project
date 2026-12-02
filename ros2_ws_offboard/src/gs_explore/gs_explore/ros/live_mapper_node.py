"""Live 3DGS mapping while you teleoperate: no planner, no goals (scripts/teleop_3dgs.sh).

    /keyframe/{color,depth,camera_info,pose}  (keyframe_bridge, GLIM poses in glim_map)
        -> LiveMapper (the planner's own mapper: onboard.yaml)
        -> /gs_explore/render     sensor_msgs/Image  [camera | splat render | GauSS-MI uncertainty]
           /gs_explore/gaussians  sensor_msgs/PointCloud2 (glim_map): Gaussian centers, colored
           /gs_explore/status     std_msgs/String JSON: keyframes, Gaussians, loss, PSNR, timings
           <out>/map_latest.ply   every --snapshot-every-s, and map_final.ply on Ctrl+C

New keyframes are trained on as they arrive (train.iters_per_cycle each batch); between
batches it keeps refining (--refine-iters per loop) so the map sharpens while you stand still.

    python -m gs_explore.ros.live_mapper_node --config <onboard.yaml> --out DIR
"""

from __future__ import annotations

import argparse
import json
import logging
import signal
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import String

from gs_explore.core.config import load_config
from gs_explore.online.live import LiveMapper
from gs_explore.ros.bridge import FrameAssembler, stamp_to_ns

_KEYFRAME_QOS = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                           history=QoSHistoryPolicy.KEEP_LAST, depth=10)


def cloud_msg(xyz: np.ndarray, rgb: np.ndarray, frame_id: str, stamp) -> PointCloud2:
    n = len(xyz)
    data = np.zeros(n, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4')])
    data['x'], data['y'], data['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    r, g, b = (rgb[:, i].astype(np.uint32) for i in range(3))
    data['rgb'] = (r << 16) | (g << 8) | b
    msg = PointCloud2()
    msg.header.frame_id, msg.header.stamp = frame_id, stamp
    msg.height, msg.width = 1, n
    msg.fields = [PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                  PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                  PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
                  PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1)]
    msg.is_bigendian, msg.point_step, msg.row_step, msg.is_dense = False, 16, 16 * n, True
    msg.data = data.tobytes()
    return msg


def image_msg(rgb: np.ndarray, frame_id: str, stamp) -> Image:
    msg = Image()
    msg.header.frame_id, msg.header.stamp = frame_id, stamp
    msg.height, msg.width = rgb.shape[:2]
    msg.encoding, msg.is_bigendian, msg.step = 'rgb8', 0, rgb.shape[1] * 3
    msg.data = np.ascontiguousarray(rgb).tobytes()
    return msg


class LiveMapperNode(Node):
    def __init__(self, cfg):
        super().__init__('gs_live_mapper')
        self.cfg = cfg
        r = cfg.ros
        self.frames = FrameAssembler(cfg.camera.depth_scale)
        self.new_frames = threading.Event()
        for topic, part, typ in ((r.keyframe_color, 'color', Image), (r.keyframe_depth, 'depth', Image),
                                 (r.keyframe_camera_info, 'info', CameraInfo),
                                 (r.keyframe_pose, 'pose', PoseStamped)):
            self.create_subscription(typ, topic, self._make_cb(part), _KEYFRAME_QOS)
        self.render_pub = self.create_publisher(Image, '/gs_explore/render', 2)
        self.cloud_pub = self.create_publisher(PointCloud2, '/gs_explore/gaussians', 2)
        self.status_pub = self.create_publisher(String, '/gs_explore/status', 10)

    def _make_cb(self, part):
        def cb(msg):
            try:
                self.frames.add(part, stamp_to_ns(msg.header.stamp), msg.pose if part == 'pose' else msg)
                if part == 'pose':
                    self.new_frames.set()
            except ValueError as exc:
                self.get_logger().error(str(exc))
        return cb


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', required=True, help='onboard.yaml (uncertainty.method gaussmi)')
    ap.add_argument('--out', required=True, help='directory for map_latest.ply / map_final.ply')
    ap.add_argument('--publish-every-s', type=float, default=2.0)
    ap.add_argument('--snapshot-every-s', type=float, default=60.0)
    ap.add_argument('--refine-iters', type=int, default=50, help='training steps per idle loop')
    ap.add_argument('--max-points', type=int, default=50000, help='Gaussians sent to RViz')
    args, ros_args = ap.parse_known_args(argv)
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(name)s: %(message)s')
    cfg = load_config(args.config, expect_mode='online')

    from gs_explore.core.determinism import seed_everything
    mapper = LiveMapper(cfg, generator=seed_everything(cfg.seed, cfg.train.deterministic))
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    rclpy.init(args=ros_args)
    node = LiveMapperNode(cfg)
    log = node.get_logger()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())   # docker stop -> save and exit
    log.info(f'live mapping with {cfg.source_path}; waiting for /keyframe/* (keyframe_bridge)')

    last_pub = last_snap = 0.0
    rc = 0
    try:
        while not stop.is_set():
            frames = node.frames.drain()
            if frames:
                n = mapper.ingest(frames)
                if n:
                    st = mapper.status()
                    log.info(f"+{n} keyframe(s): {st['keyframes']} total, {st['gaussians']} Gaussians, "
                             f"loss {st['loss']}")
            elif mapper.backend.keyframes:
                mapper.refine(args.refine_iters)
            else:
                node.new_frames.wait(timeout=0.5)
                node.new_frames.clear()
                continue
            now = time.monotonic()
            if now - last_pub >= args.publish_every_s:
                last_pub = now
                stamp = node.get_clock().now().to_msg()
                st = mapper.status()
                panel, score = mapper.panel()
                if panel is not None:
                    node.render_pub.publish(image_msg(panel, cfg.ros.camera_frame, stamp))
                    st['psnr_latest_keyframe'] = None if score is None or not np.isfinite(score) else round(score, 2)
                xyz, rgb = mapper.cloud(args.max_points)
                node.cloud_pub.publish(cloud_msg(xyz, rgb, cfg.ros.world_frame, stamp))
                node.status_pub.publish(String(data=json.dumps(st)))
            if now - last_snap >= args.snapshot_every_s:
                last_snap = now
                mapper.save(out / 'map_latest.ply')
    except KeyboardInterrupt:
        pass
    except Exception:  # noqa: BLE001
        logging.exception('live mapper failed')
        rc = 1
    finally:
        path = mapper.save(out / 'map_final.ply')
        print(f'saved {path}' if path else 'no keyframes arrived; nothing saved', flush=True)
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
