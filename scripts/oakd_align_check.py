#!/usr/bin/env python3
"""Save one synced OAK-D color + depth pair and a 50/50 alignment overlay.

Design doc §2.1 check 3. Run with oakd_publisher up (inside the dev container):

    python3 scripts/oakd_align_check.py [--out /tmp/rover/oakd_align] [--max-depth 5.0]

Writes color.png, depth_16u.png (raw mm), depth_color.png and blend.png, plus
the CameraInfo K of both streams. Edges (door frames, table legs) in blend.png
should line up across the whole image, corners included.
"""
import argparse
import os

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


class AlignCheck(Node):
    def __init__(self, out_dir, max_depth_m):
        super().__init__('oakd_align_check')
        self.out_dir = out_dir
        self.max_depth_mm = max_depth_m * 1000.0
        self.bridge = CvBridge()
        self.done = False
        subs = [
            message_filters.Subscriber(self, Image, '/oakd/color/image_raw'),
            message_filters.Subscriber(self, Image, '/oakd/depth/image_raw'),
            message_filters.Subscriber(self, CameraInfo, '/oakd/color/camera_info'),
            message_filters.Subscriber(self, CameraInfo, '/oakd/depth/camera_info'),
        ]
        # Exact stamps: the publisher gives color and depth the same capture time.
        self.sync = message_filters.TimeSynchronizer(subs, 10)
        self.sync.registerCallback(self.cb)
        self.skip = 15  # let auto-exposure settle for ~1 s first

    def cb(self, color_msg, depth_msg, color_info, depth_info):
        if self.done:
            return
        if self.skip > 0:
            self.skip -= 1
            return
        color = self.bridge.imgmsg_to_cv2(color_msg, 'bgr8')
        depth = self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough')
        if depth.shape[:2] != color.shape[:2]:
            self.get_logger().error(f'size mismatch: color {color.shape} depth {depth.shape}')
            depth = cv2.resize(depth, (color.shape[1], color.shape[0]),
                               interpolation=cv2.INTER_NEAREST)
        valid = depth > 0
        scaled = np.clip(depth.astype(np.float32) / self.max_depth_mm, 0, 1)
        depth_color = cv2.applyColorMap((scaled * 255).astype(np.uint8), cv2.COLORMAP_JET)
        depth_color[~valid] = 0
        blend = cv2.addWeighted(color, 0.5, depth_color, 0.5, 0)

        os.makedirs(self.out_dir, exist_ok=True)
        cv2.imwrite(os.path.join(self.out_dir, 'color.png'), color)
        cv2.imwrite(os.path.join(self.out_dir, 'depth_16u.png'), depth)
        cv2.imwrite(os.path.join(self.out_dir, 'depth_color.png'), depth_color)
        cv2.imwrite(os.path.join(self.out_dir, 'blend.png'), blend)
        with open(os.path.join(self.out_dir, 'info.txt'), 'w') as f:
            f.write(f'stamp {color_msg.header.stamp.sec}.{color_msg.header.stamp.nanosec:09d}\n')
            f.write(f'color {color_info.width}x{color_info.height} K={list(color_info.k)} '
                    f'D={list(color_info.d)} ({color_info.distortion_model})\n')
            f.write(f'depth {depth_info.width}x{depth_info.height} K={list(depth_info.k)} '
                    f'D={list(depth_info.d)} ({depth_info.distortion_model})\n')
            f.write(f'depth encoding {depth_msg.encoding}, valid {valid.mean() * 100:.1f}%\n')
        self.get_logger().info(
            f'saved to {self.out_dir} (depth valid {valid.mean() * 100:.1f}%)')
        self.done = True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='/tmp/rover/oakd_align')
    ap.add_argument('--max-depth', type=float, default=5.0, help='colormap range, meters')
    args = ap.parse_args()
    rclpy.init()
    node = AlignCheck(args.out, args.max_depth)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.5)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
