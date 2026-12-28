#!/usr/bin/env python3
"""Capture one color + one depth image from a (simulated) camera and save as PNG.

Decodes sensor_msgs/Image directly (no cv_bridge), so it works even when
cv_bridge's compiled bindings mismatch the installed NumPy ABI.

Usage:
    ros2 run panda_camera_gazebo capture_images.py
    ros2 run panda_camera_gazebo capture_images.py --color /camera/camera/image_raw \
        --depth /camera/camera/depth/image_raw --out /tmp
"""
import argparse
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def decode_image(msg):
    """Return an 8-bit BGR numpy array for color, or float32 for depth."""
    if msg.encoding in ('rgb8', 'bgr8', '8UC3'):
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            arr = arr[:, :, ::-1]  # rgb -> bgr for cv2
        return arr.astype(np.uint8)
    if msg.encoding in ('32FC1',):
        return np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)
    if msg.encoding in ('16UC1', 'mono16'):
        return np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
    raise RuntimeError(f'Unsupported encoding: {msg.encoding}')


class CameraCapture(Node):
    def __init__(self, color_topic, depth_topic):
        super().__init__('camera_capture')
        self.color = None
        self.depth = None
        self.color_sub = self.create_subscription(
            Image, color_topic, self.color_cb, qos_profile_sensor_data)
        self.depth_sub = self.create_subscription(
            Image, depth_topic, self.depth_cb, qos_profile_sensor_data)
        self.get_logger().info(f'Waiting for {color_topic} and {depth_topic} ...')

    def color_cb(self, msg):
        if self.color is None:
            try:
                self.color = decode_image(msg)
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f'color decode failed: {e}')

    def depth_cb(self, msg):
        if self.depth is None:
            try:
                self.depth = decode_image(msg)
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f'depth decode failed: {e}')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--color', default='/camera/camera/image_raw')
    parser.add_argument('--depth', default='/camera/camera/depth/image_raw')
    parser.add_argument('--out', default='/tmp')
    parser.add_argument('--timeout', type=float, default=20.0)
    args = parser.parse_args()

    rclpy.init()
    node = CameraCapture(args.color, args.depth)

    deadline = time.time() + args.timeout
    try:
        while rclpy.ok() and (node.color is None or node.depth is None):
            rclpy.spin_once(node, timeout_sec=0.2)
            if time.time() > deadline:
                break
    except KeyboardInterrupt:
        pass

    os.makedirs(args.out, exist_ok=True)

    if node.color is not None:
        color_path = os.path.join(args.out, 'camera_color.png')
        cv2.imwrite(color_path, node.color)
        print(f'COLOR OK -> {color_path}  shape={node.color.shape}')

    if node.depth is not None:
        d = node.depth.astype(np.float32)
        finite = np.isfinite(d)

        # Raw depth as a 16-bit millimeter PNG (no float->8bit warning).
        dmm = np.nan_to_num(d, nan=0.0, posinf=0.0, neginf=0.0)
        dmm = np.clip(dmm, 0.0, 65.535)
        d16 = (dmm * 1000.0).astype(np.uint16)
        depth_path = os.path.join(args.out, 'camera_depth_raw.png')
        cv2.imwrite(depth_path, d16)

        # Colormapped preview (NaN/inf -> 0).
        vmin = float(np.nanmin(d[finite])) if finite.any() else 0.0
        vmax = float(np.nanmax(d[finite])) if finite.any() else 1.0
        norm = np.zeros_like(d)
        if vmax > vmin:
            norm = np.clip((d - vmin) / (vmax - vmin), 0.0, 1.0)
        norm8 = (norm * 255.0).astype(np.uint8)
        preview = cv2.applyColorMap(norm8, cv2.COLORMAP_JET)
        preview_path = os.path.join(args.out, 'camera_depth_preview.png')
        cv2.imwrite(preview_path, preview)

        print(f'DEPTH OK -> {depth_path}  shape={node.depth.shape}  dtype={node.depth.dtype}')
        print(f'DEPTH preview -> {preview_path}')
        print(f'DEPTH stats -> min={vmin:.3f} m, max={vmax:.3f} m, '
              f'valid_pixels={int(finite.sum())}/{d.size}')

    if node.color is None:
        print('COLOR: NO DATA (timeout)')
    if node.depth is None:
        print('DEPTH: NO DATA (timeout)')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
