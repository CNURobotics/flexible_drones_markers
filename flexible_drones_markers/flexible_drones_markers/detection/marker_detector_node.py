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

"""
Marker detection node with TF2 pose transform.

Subscribes to a camera image topic, runs a configurable marker detector
backend, and publishes the detected marker ID and its pose transformed into
a desired world frame.

Parameters
----------
image_topic : str
    Base camera image topic to subscribe to.  When publish_compressed is True,
    '/compressed' is appended.  (default: 'camera/image_raw')
camera_info_topic : str
    Camera calibration topic. An empty value uses ``camera_info`` beside the
    configured image topic. (default: '')
publish_compressed : bool
    Subscribe to sensor_msgs/CompressedImage when True, sensor_msgs/Image when
    False.  Match this with the camera node setting.  (default: True)
id_topic : str
    Topic on which to publish the detected marker ID string.
    Publishes 'unknown' when no marker is detected.
    (default: 'marker/id')
pose_topic : str
    Topic on which to publish the transformed marker PoseStamped.
    Only published when a marker is detected.
    (default: 'marker/pose')
target_frame : str
    TF frame to transform the detected pose into.  (default: 'map')
tf_timeout : float
    Seconds to wait for a TF transform before giving up.  (default: 0.1)
detector_type : str
    Detector backend to use.  Either a registry shortname ('aruco') or a
    fully-qualified Python class path
    ('my_pkg.my_module.MyDetector').  (default: 'aruco')
publish_unknown_id : bool
    When True, publish 'unknown' on id_topic even when no marker is found.
    Set False to publish only on positive detections.  (default: True)

Additional parameters are declared by the chosen detector backend (see its
:meth:`declare_parameters` method) and forwarded to it during setup.

"""

from __future__ import annotations

import importlib

from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

import tf2_ros
import tf2_geometry_msgs  # noqa: F401  registers PoseStamped transform support

from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from .marker_detector_base import MarkerDetectorBase

from geometry_msgs.msg import PoseStamped, TransformStamped

_DETECTOR_REGISTRY: dict[str, str] = {
    'aruco': 'flexible_drones_markers.detection.aruco_detector.ArucoDetector',
    'apriltag': 'flexible_drones_markers.detection.apriltag_detector.AprilTagDetector',

}


def _resolve_image_topic(base_topic: str, publish_compressed: bool) -> str:
    """Return the effective ROS image topic for raw or compressed transport."""
    topic = base_topic.rstrip('/')
    if topic.endswith('/compressed'):
        topic = topic[:-len('/compressed')]
    if publish_compressed:
        return f'{topic}/compressed'
    return topic


def _resolve_camera_info_topic(image_topic: str, camera_info_topic: str) -> str:
    """Return an explicit topic or the ``camera_info`` sibling of the image."""
    if camera_info_topic:
        return camera_info_topic
    image_topic = _resolve_image_topic(image_topic, publish_compressed=False)
    parent, separator, _ = image_topic.rpartition('/')
    return f'{parent}{separator}camera_info'


def _load_detector_class(type_str: str) -> type:
    """
    Load a detector class by shortname or fully-qualified class path.

    :param type_str: Registry key (e.g. ``'aruco'``) or dotted module.ClassName.
    :returns: The detector class (not instantiated).
    :raises ImportError: If the class cannot be loaded.
    """
    fqn = _DETECTOR_REGISTRY.get(type_str, type_str)
    parts = fqn.rsplit('.', 1)
    if len(parts) != 2:
        raise ImportError(f'Cannot resolve detector class from "{type_str}".')
    module = importlib.import_module(parts[0])
    return getattr(module, parts[1])


class MarkerDetectorNode(Node):
    """
    ROS 2 node that runs a marker detector and publishes results in a world frame.

    The detector backend is selected via the ``detector_type`` parameter.
    Each image callback calls :meth:`MarkerDetectorBase.detect`, then uses
    tf2 to transform the camera-frame pose into ``target_frame`` before
    publishing.
    """

    def __init__(self, **kwargs):
        """Initialize detector, TF2 buffer, subscribers, and publishers."""
        super().__init__('marker_detector_node', **kwargs)

        self.declare_parameter('image_topic', 'camera/image_raw')
        self.declare_parameter('camera_info_topic', '')
        self.declare_parameter('id_topic', 'marker/id')
        self.declare_parameter('pose_topic', 'marker/pose')
        self.declare_parameter('target_frame', 'map')
        self.declare_parameter('tf_timeout', 0.1)
        self.declare_parameter('detector_type', 'aruco')
        self.declare_parameter('publish_unknown_id', True)
        self.declare_parameter('publish_compressed', True)

        self.declare_parameter('broadcast_tf', True)
        self.declare_parameter('marker_frame_prefix', 'marker_')

        image_topic_base = self.get_parameter('image_topic').value
        camera_info_topic = _resolve_camera_info_topic(
            image_topic_base, self.get_parameter('camera_info_topic').value
        )
        id_topic = self.get_parameter('id_topic').value
        pose_topic = self.get_parameter('pose_topic').value
        self._target_frame = self.get_parameter('target_frame').value
        tf_timeout = float(self.get_parameter('tf_timeout').value)
        detector_type = self.get_parameter('detector_type').value
        self._publish_unknown_id = bool(self.get_parameter('publish_unknown_id').value)
        self._publish_compressed = bool(self.get_parameter('publish_compressed').value)

        self._broadcast_tf = bool(self.get_parameter('broadcast_tf').value)
        self._marker_frame_prefix = self.get_parameter('marker_frame_prefix').value

        image_topic = _resolve_image_topic(image_topic_base, self._publish_compressed)

        self._tf_timeout = Duration(seconds=tf_timeout)

        self._detector = self._init_detector(detector_type)

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._tf_broadcaster = TransformBroadcaster(self)
        # Serialize calibration updates with image processing. TransformListener uses
        # its own reentrant group, so the second executor thread can still receive TF
        # while an image callback waits for an exact-timestamp transform.
        self._sensor_callback_group = MutuallyExclusiveCallbackGroup()
        sensor_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
        )

        marker_qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self._id_pub = self.create_publisher(String, id_topic, marker_qos)
        self._pose_pub = self.create_publisher(PoseStamped, pose_topic, marker_qos)
        image_msg_type = CompressedImage if self._publish_compressed else Image
        self._image_sub = self.create_subscription(
            image_msg_type,
            image_topic,
            self._image_callback,
            sensor_qos,
            callback_group=self._sensor_callback_group,
        )
        self._camera_info_sub = self.create_subscription(
            CameraInfo,
            camera_info_topic,
            self._camera_info_callback,
            sensor_qos,
            callback_group=self._sensor_callback_group,
        )

        self.get_logger().info(
            f'MarkerDetectorNode started.\n'
            f'  detector      : {detector_type}\n'
            f'  image base    : {image_topic_base}\n'
            f'  image topic   : {image_topic}\n'
            f'  camera info   : {camera_info_topic}\n'
            f'  compressed    : {self._publish_compressed}\n'
            f'  id topic      : {id_topic}\n'
            f'  pose topic    : {pose_topic}\n'
            f'  target frame  : {self._target_frame}\n'
            f'  tf timeout    : {tf_timeout:.3f} s'
        )

    def _init_detector(self, detector_type: str) -> MarkerDetectorBase:
        """Load, instantiate, and configure the detector backend."""
        try:
            cls = _load_detector_class(detector_type)
        except (ImportError, AttributeError) as exc:
            self.get_logger().error(
                f'MarkerDetectorNode: failed to load detector "{detector_type}": {exc}'
            )
            raise

        detector = cls()

        params = {}
        for name, default in detector.declare_parameters():
            # ROS infers BYTE_ARRAY from an empty list, which rejects numeric overrides.
            descriptor = ParameterDescriptor(dynamic_typing=isinstance(default, list) and not default)
            params[name] = self.declare_parameter(name, default, descriptor).value

        detector.setup(self.get_logger(), params)
        return detector

    def _transform_pose(self, pose_in_camera: PoseStamped) -> PoseStamped | None:
        """Transform pose from camera frame to target_frame using tf2."""
        try:
            return self._tf_buffer.transform(
                pose_in_camera, self._target_frame, timeout=self._tf_timeout
            )
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
        ) as exc:
            self.get_logger().warning(
                f'MarkerDetectorNode: TF transform '
                f'"{pose_in_camera.header.frame_id}" → "{self._target_frame}" failed: {exc}',
                throttle_duration_sec=5.0,
            )
            return None

    def _camera_info_callback(self, camera_info: CameraInfo) -> None:
        """Forward the latest camera calibration to the detector backend."""
        self._detector.update_camera_info(camera_info)

    def _broadcast_marker_tf(self, marker_id: str, pose_in_target: PoseStamped) -> None:
        """Broadcast the timestamped detection relative to the target frame."""
        t = TransformStamped()
        t.header.stamp = pose_in_target.header.stamp
        t.header.frame_id = pose_in_target.header.frame_id
        t.child_frame_id = f'{self._marker_frame_prefix}{marker_id}'

        t.transform.translation.x = pose_in_target.pose.position.x
        t.transform.translation.y = pose_in_target.pose.position.y
        t.transform.translation.z = pose_in_target.pose.position.z
        t.transform.rotation = pose_in_target.pose.orientation

        self._tf_broadcaster.sendTransform(t)

    def _image_callback(self, image_msg: Image | CompressedImage) -> None:
        """Detect all markers, transform each pose, and publish results."""
        detections = self._detector.detect(image_msg)

        if not detections:
            if self._publish_unknown_id:
                id_msg = String()
                id_msg.data = MarkerDetectorBase.UNKNOWN
                self._id_pub.publish(id_msg)
            return

        for marker_id, pose_in_camera in detections:
            id_msg = String()
            id_msg.data = marker_id
            self._id_pub.publish(id_msg)

            if pose_in_camera is None:
                continue

            pose_in_target = self._transform_pose(pose_in_camera)
            if pose_in_target is not None:
                self._pose_pub.publish(pose_in_target)
                if self._broadcast_tf:
                    self._broadcast_marker_tf(marker_id, pose_in_target)


def main(args=None):
    """Run the marker detector node."""
    rclpy.init(args=args)
    node = MarkerDetectorNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
