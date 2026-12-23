#!/usr/bin/env python3

# Copyright 2026 Christopher Newport University
# Capable Humanitarian Robotics and Intelligent Systems Lab (CHRISLAB)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Republish compressed camera images with optional CPU rectification."""

from __future__ import annotations

import math
import threading

import cv2
from flexible_drones_camera.image_conversion import bgr8_to_image, image_to_bgr8, require_bgr8

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Header

from .monocular_rectifier import MonocularRectifier

_CAMERA_INFO_HISTORY = 32


def _parse_reliability(value: str) -> QoSReliabilityPolicy:
    """Return a QoS reliability policy from a parameter string."""
    normalized = str(value).lower()
    if normalized in ('best_effort', 'besteffort', 'best-effort'):
        return QoSReliabilityPolicy.BEST_EFFORT
    return QoSReliabilityPolicy.RELIABLE


def _sibling_topic(topic: str, name: str) -> str:
    """Return another topic relative to the same namespace."""
    parent, separator, _ = topic.rpartition('/')
    return f'{parent}{separator}{name}'


def _frame_key(header: Header) -> tuple[int, int, str]:
    """Identify a frame by its acquisition timestamp and optical frame."""
    return header.stamp.sec, header.stamp.nanosec, header.frame_id


class CompressedImageRepublisherNode(Node):
    """Decode compressed images and optionally publish a rectified stream."""

    def __init__(self, **kwargs):
        """Initialize subscriber and publisher."""
        super().__init__('compressed_image_republisher_node', **kwargs)

        self.declare_parameter('compressed_topic', 'camera/image_raw/compressed')
        self.declare_parameter('raw_topic', 'camera/image_raw')
        self.declare_parameter('rectify', False)
        self.declare_parameter('camera_info_topic', '')
        self.declare_parameter('rectified_image_topic', '')
        self.declare_parameter('rectified_camera_info_topic', '')
        self.declare_parameter('camera_info_timeout', 0.03)
        self.declare_parameter('encoding', 'bgr8')
        self.declare_parameter('input_reliability', 'best_effort')
        self.declare_parameter('output_reliability', 'best_effort')
        self.declare_parameter('qos_depth', 1)
        self.declare_parameter('delay_ema_alpha', 0.1)
        self.declare_parameter('stats_log_period', 10.0)

        compressed_topic = self.get_parameter('compressed_topic').value
        raw_topic = self.get_parameter('raw_topic').value
        self._encoding = self.get_parameter('encoding').value
        require_bgr8(self._encoding)
        input_reliability = self.get_parameter('input_reliability').value
        output_reliability = self.get_parameter('output_reliability').value
        qos_depth = int(self.get_parameter('qos_depth').value)
        self._delay_ema_alpha = float(self.get_parameter('delay_ema_alpha').value)
        stats_log_period = float(self.get_parameter('stats_log_period').value)

        input_qos = QoSProfile(
            depth=qos_depth,
            reliability=_parse_reliability(input_reliability),
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        output_qos = QoSProfile(
            depth=qos_depth,
            reliability=_parse_reliability(output_reliability),
            durability=QoSDurabilityPolicy.VOLATILE,
        )

        self._latest_msg = None
        self._latest_msg_lock = threading.Lock()
        self._msg_available = threading.Event()
        self._stop_event = threading.Event()
        self._camera_info_available = threading.Condition()
        self._camera_infos: dict[tuple[int, int, str], CameraInfo] = {}
        self._skipped_count = 0
        self._published_count = 0
        self._delay_ema = None
        self._last_stats_log_time = self.get_clock().now()
        self._stats_log_period_ns = int(stats_log_period * 1e9)
        self._raw_pub = self.create_publisher(Image, raw_topic, output_qos)
        self._compressed_sub = self.create_subscription(
            CompressedImage,
            compressed_topic,
            self._compressed_callback,
            input_qos,
        )
        self._rectifier = None
        if self.get_parameter('rectify').value:
            camera_info_topic = self.get_parameter('camera_info_topic').value or _sibling_topic(
                compressed_topic.removesuffix('/compressed'), 'camera_info'
            )
            rectified_image_topic = self.get_parameter('rectified_image_topic').value or _sibling_topic(
                raw_topic, 'rectified/image_rect'
            )
            rectified_info_topic = self.get_parameter('rectified_camera_info_topic').value or _sibling_topic(
                rectified_image_topic, 'camera_info'
            )
            topics = (compressed_topic, raw_topic, camera_info_topic, rectified_image_topic, rectified_info_topic)
            if len({self.resolve_topic_name(topic) for topic in topics}) != len(topics):
                raise ValueError('Image and CameraInfo topics must be distinct when rectification is enabled')
            self._camera_info_timeout = self.get_parameter('camera_info_timeout').value
            if not math.isfinite(self._camera_info_timeout) or self._camera_info_timeout < 0:
                raise ValueError('camera_info_timeout must be finite and non-negative')

            info_qos = QoSProfile(
                depth=_CAMERA_INFO_HISTORY,
                reliability=input_qos.reliability,
                durability=input_qos.durability,
            )
            self._camera_info_sub = self.create_subscription(
                CameraInfo, camera_info_topic, self._camera_info_callback, info_qos
            )
            self._rectified_pub = self.create_publisher(Image, rectified_image_topic, output_qos)
            self._rectified_info_pub = self.create_publisher(CameraInfo, rectified_info_topic, output_qos)
            self._rectifier = MonocularRectifier()
            self.get_logger().info(
                f'CPU rectification enabled. CameraInfo input: {camera_info_topic}. '
                f'Outputs: {rectified_image_topic}, {rectified_info_topic}.'
            )

        self._worker_thread = threading.Thread(
            target=self._publish_loop,
            name='compressed_image_republisher_thread',
            daemon=True,
        )
        self._worker_thread.start()

        self.get_logger().info(
            f'CompressedImageRepublisherNode started.\n'
            f'  compressed topic  : {compressed_topic}\n'
            f'  raw topic         : {raw_topic}\n'
            f'  encoding          : {self._encoding}\n'
            f'  input reliability : {input_reliability}\n'
            f'  output reliability: {output_reliability}\n'
            f'  delay EMA alpha   : {self._delay_ema_alpha:.3f}\n'
            f'  stats log period  : {stats_log_period:.1f} s'
        )

    def _compressed_callback(self, compressed_msg: CompressedImage) -> None:
        """Store the newest compressed image and drop older queued work."""
        with self._latest_msg_lock:
            if self._latest_msg is not None:
                self._skipped_count += 1
            self._latest_msg = compressed_msg
        self._msg_available.set()

    def _take_latest_msg(self) -> CompressedImage | None:
        """Return and clear the newest compressed image."""
        with self._latest_msg_lock:
            compressed_msg = self._latest_msg
            self._latest_msg = None
        return compressed_msg

    def _camera_info_callback(self, info: CameraInfo) -> None:
        """Cache a bounded history to match camera info arriving in either order."""
        with self._camera_info_available:
            self._camera_infos[_frame_key(info.header)] = info
            if len(self._camera_infos) > _CAMERA_INFO_HISTORY:
                del self._camera_infos[next(iter(self._camera_infos))]
            self._camera_info_available.notify()

    def _publish_rectified(self, frame, header: Header) -> None:
        """Publish a rectified image and calibration after an exact match."""
        key = _frame_key(header)
        with self._camera_info_available:
            self._camera_info_available.wait_for(
                lambda: key in self._camera_infos or self._stop_event.is_set(),
                timeout=self._camera_info_timeout,
            )
            info = self._camera_infos.pop(key, None)
        if self._stop_event.is_set():
            return
        if info is None:
            self.get_logger().warning(
                'Skipping rectification: no CameraInfo with the same stamp and frame ID.',
                throttle_duration_sec=5.0,
            )
            return

        try:
            rectified, rectified_info = self._rectifier.rectify(frame, info)
            rectified_msg = bgr8_to_image(rectified)
        except (cv2.error, ValueError, TypeError) as exc:
            self.get_logger().warning(f'Skipping rectification: {exc}', throttle_duration_sec=5.0)
            return

        rectified_msg.header = header
        self._rectified_info_pub.publish(rectified_info)
        self._rectified_pub.publish(rectified_msg)

    def _update_delay_stats(self, compressed_msg: CompressedImage) -> None:
        """Update and periodically log delay statistics."""
        now = self.get_clock().now()
        try:
            timestamp = rclpy.time.Time.from_msg(compressed_msg.header.stamp)
        except ValueError as exc:
            self.get_logger().warning(
                f'Skipping delay sample for invalid timestamp: {exc}', throttle_duration_sec=5.0,
            )
            with self._latest_msg_lock:
                self._published_count += 1
            return
        delay = (now - timestamp).nanoseconds / 1e9

        alpha = max(0.0, min(1.0, self._delay_ema_alpha))
        with self._latest_msg_lock:
            if self._delay_ema is None:
                self._delay_ema = delay
            else:
                self._delay_ema = alpha * delay + (1.0 - alpha) * self._delay_ema
            self._published_count += 1

            elapsed_ns = (now - self._last_stats_log_time).nanoseconds
            if elapsed_ns < self._stats_log_period_ns:
                return

            skipped_count = self._skipped_count
            published_count = self._published_count
            delay_ema = self._delay_ema
            self._skipped_count = 0
            self._published_count = 0
            self._last_stats_log_time = now

        self.get_logger().info(
            f'CompressedImageRepublisherNode stats: '
            f'delay_ema={delay_ema:.3f} s, '
            f'published={published_count}, skipped={skipped_count}'
        )

    def _publish_compressed_msg(self, compressed_msg: CompressedImage) -> bool:
        """Decode and republish one compressed image."""
        try:
            frame = image_to_bgr8(compressed_msg)
            raw_msg = bgr8_to_image(frame)
        except Exception as exc:  # noqa: B902
            self.get_logger().warning(
                f'CompressedImageRepublisherNode: decode failed: {exc}',
                throttle_duration_sec=5.0,
            )
            return False

        raw_msg.header = compressed_msg.header
        self._raw_pub.publish(raw_msg)
        self._update_delay_stats(compressed_msg)
        if self._rectifier is not None:
            self._publish_rectified(frame, raw_msg.header)
        return True

    def _publish_loop(self) -> None:
        """Republish only the newest compressed image when one is available."""
        while not self._stop_event.is_set():
            self._msg_available.wait()
            self._msg_available.clear()

            compressed_msg = self._take_latest_msg()
            if compressed_msg is not None:
                self._publish_compressed_msg(compressed_msg)

    def destroy_node(self) -> None:
        """Stop the worker thread before destroying the node."""
        self._stop_event.set()
        self._msg_available.set()
        with self._camera_info_available:
            self._camera_info_available.notify()
        self._worker_thread.join(timeout=1.0)
        super().destroy_node()


def main(args=None):
    """Run the compressed image republisher node."""
    rclpy.init(args=args)
    node = CompressedImageRepublisherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
