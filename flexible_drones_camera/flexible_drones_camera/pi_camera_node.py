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
Raspberry Pi camera interface node with integrated sensor gate.

Captures frames from a Raspberry Pi camera (via picamera2) or an OpenCV-
compatible camera and publishes them as sensor_msgs/CompressedImage by default.
A std_msgs/Bool
gate topic controls whether frames are forwarded to the output topic —
identical in semantics to the flexbe_moveit2 SensorGateNode pattern, but
embedded directly so the camera bringup does not require a separate gate
process.  When the gate is closed, frames are not captured.

Parameters
----------
image_topic : str
    Base output topic for captured images.  When publish_compressed is True,
    '/compressed' is appended.  (default: 'camera/image_raw')
camera_info_topic : str
    Output topic for camera calibration info.  (default: 'camera/camera_info')
frame_id : str
    TF frame id stamped on every image header.  (default: 'camera_optical_frame')
image_width : int
    Capture width in pixels.  (default: 640)
image_height : int
    Capture height in pixels.  (default: 480)
fps : float
    Target capture and publish rate in Hz.  (default: 30.0)
gate_topic : str
    std_msgs/Bool topic that opens (True) or closes (False) the gate.
    When the gate is closed images are not captured or published.
    (default: 'camera/sensor_gate')
gate_initially_open : bool
    Initial gate state at node startup.  (default: True)
camera_index : int
    Camera index for Picamera2 or the OpenCV VideoCapture fallback.
    (default: 0)
encoding : str
    ROS output encoding. Only bgr8 is supported.  (default: 'bgr8')
publish_compressed : bool
    Publish sensor_msgs/CompressedImage when True, sensor_msgs/Image when False.
    (default: True)
compressed_format : str
    Compressed image format.  (default: 'jpg')
jpeg_quality : int
    JPEG quality from 1 to 100 when compressed_format is 'jpg' or 'jpeg'.
    Lower values reduce bandwidth at the cost of image detail.  (default: 80)
image_reliability : str
    Image and camera_info QoS reliability, either 'reliable' or 'best_effort'.
    (default: 'best_effort')
camera_name : str
    Camera name written to the YAML metadata.  Empty uses the node namespace.
    (default: '')
camera_info_url : str
    Standard ROS calibration YAML path or file:// URL.  Loaded at startup and
    updated by set_camera_info.  (default: '~/.ros/camera_info/camera.yaml')

"""

from __future__ import annotations

import math
from pathlib import Path
import threading
import time
from urllib.parse import unquote, urlparse

from builtin_interfaces.msg import Time
import cv2
from flexible_drones_camera.image_conversion import bgr8_to_image, require_bgr8
from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from sensor_msgs.srv import SetCameraInfo
from std_msgs.msg import Bool
from tf2_ros import StaticTransformBroadcaster
import yaml

try:
    from picamera2 import Picamera2
    _PICAMERA2_AVAILABLE = True
except ImportError:
    _PICAMERA2_AVAILABLE = False


def _resolve_image_topic(base_topic: str, publish_compressed: bool) -> str:
    """Return the effective ROS image topic for raw or compressed transport."""
    topic = base_topic.rstrip('/')
    if topic.endswith('/compressed'):
        topic = topic[:-len('/compressed')]
    if publish_compressed:
        return f'{topic}/compressed'
    return topic


def _compressed_format(value: str) -> str:
    """Normalize supported codecs before starting the camera worker."""
    codec = value.lower().removeprefix('.')
    if codec not in ('jpg', 'jpeg', 'png'):
        raise ValueError(f'Unsupported compressed_format {value!r}. Use jpg, jpeg or png.')
    return 'jpg' if codec == 'jpeg' else codec


def _parse_reliability(value: str) -> QoSReliabilityPolicy:
    """Return a QoS reliability policy from a parameter string."""
    normalized = str(value).lower()
    if normalized in ('best_effort', 'besteffort', 'best-effort'):
        return QoSReliabilityPolicy.BEST_EFFORT
    return QoSReliabilityPolicy.RELIABLE


class PiCameraNode(Node):
    """
    Publish camera frames from a Raspberry Pi camera or OpenCV-compatible device.

    Integrates a sensor gate: subscribe to gate_topic (std_msgs/Bool) to enable
    or disable frame capture and publishing.  Use the matching
    FlexBE OpenSensorGateState / CloseSensorGateState states to control the gate
    from a behavior.
    """

    def __init__(self, **kwargs):
        """Initialize camera, gate, and publishers."""
        super().__init__('pi_camera_node', **kwargs)

        self.declare_parameter('image_topic', 'camera/image_raw')
        self.declare_parameter('camera_info_topic', 'camera/camera_info')
        self.declare_parameter('frame_id', 'camera_optical_frame')
        self.declare_parameter('publish_static_tf', True)
        self.declare_parameter('drone_frame_id', '')
        self.declare_parameter('camera_link_frame', 'camera_link')
        self.declare_parameter('camera_x', 0.0)
        self.declare_parameter('camera_y', 0.0)
        self.declare_parameter('camera_z', -0.1)
        self.declare_parameter('camera_roll', 0.0)
        self.declare_parameter('camera_pitch', math.pi / 2)
        self.declare_parameter('camera_yaw', 0.0)
        self.declare_parameter('image_width', 640)
        self.declare_parameter('image_height', 480)
        self.declare_parameter('fps', 30.0)
        self.declare_parameter('gate_topic', 'camera/sensor_gate')
        self.declare_parameter('gate_initially_open', True)
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('encoding', 'bgr8')
        self.declare_parameter('publish_compressed', True)
        self.declare_parameter('compressed_format', 'jpg')
        self.declare_parameter('jpeg_quality', 80)
        self.declare_parameter('image_reliability', 'best_effort')
        self.declare_parameter('camera_name', '')
        self.declare_parameter('camera_info_url', '~/.ros/camera_info/camera.yaml')

        image_topic_base = self.get_parameter('image_topic').value
        camera_info_topic = self.get_parameter('camera_info_topic').value
        self._frame_id = self.get_parameter('frame_id').value
        self._width = int(self.get_parameter('image_width').value)
        self._height = int(self.get_parameter('image_height').value)
        self._fps = float(self.get_parameter('fps').value)
        gate_topic = self.get_parameter('gate_topic').value
        self._gate_initially_open = bool(self.get_parameter('gate_initially_open').value)
        camera_index = int(self.get_parameter('camera_index').value)
        self._encoding = self.get_parameter('encoding').value
        require_bgr8(self._encoding)
        self._publish_compressed = bool(self.get_parameter('publish_compressed').value)
        self._compressed_format = _compressed_format(self.get_parameter('compressed_format').value)
        self._jpeg_quality = int(self.get_parameter('jpeg_quality').value)
        image_reliability = self.get_parameter('image_reliability').value
        configured_camera_name = str(self.get_parameter('camera_name').value).strip('/')
        namespace_camera_name = self.get_namespace().strip('/')
        self._camera_name = configured_camera_name or namespace_camera_name or 'camera'
        camera_info_url = str(self.get_parameter('camera_info_url').value)
        self._camera_info_path = self._resolve_camera_info_path(camera_info_url)
        image_topic = _resolve_image_topic(image_topic_base, self._publish_compressed)

        sensor_qos = QoSProfile(
            depth=1,
            reliability=_parse_reliability(image_reliability),
            durability=QoSDurabilityPolicy.VOLATILE,
        )

        self._camera_info_lock = threading.Lock()
        self._gate_lock = threading.Lock()
        self._gate_open = self._gate_initially_open

        image_msg_type = CompressedImage if self._publish_compressed else Image
        self._image_pub = self.create_publisher(image_msg_type, image_topic, sensor_qos)
        self._info_pub = self.create_publisher(CameraInfo, camera_info_topic, sensor_qos)
        self._gate_sub = self.create_subscription(Bool, gate_topic, self._gate_callback, 10)
        service_name = (
            'set_camera_info' if namespace_camera_name else 'camera/set_camera_info'
        )
        self._set_camera_info_service = self.create_service(
            SetCameraInfo, service_name, self._set_camera_info_callback
        )

        self._publish_static_transforms()

        self._camera = self._init_camera(camera_index, self._fps)
        self._camera_info = self._load_camera_info()
        self._uncalibrated_camera_info: CameraInfo | None = None

        self._publish_period = 1.0 / self._fps
        self._stop_event = threading.Event()
        self._worker_thread = threading.Thread(
            target=self._run_loop,
            name='pi_camera_worker_thread',
            daemon=True,
        )
        self._worker_thread.start()

        gate_state = 'open' if self._gate_open else 'closed'
        self.get_logger().info(
            f'PiCameraNode started.\n'
            f'  backend       : {"picamera2" if _PICAMERA2_AVAILABLE else "OpenCV"}\n'
            f'  resolution    : {self._width}x{self._height} @ {self._fps:.1f} Hz\n'
            f'  frame_id      : {self._frame_id}\n'
            f'  image base    : {image_topic_base}\n'
            f'  image topic   : {image_topic}\n'
            f'  compressed    : {self._publish_compressed}\n'
            f'  jpg quality   : {self._jpeg_quality}\n'
            f'  reliability   : {image_reliability}\n'
            f'  calibration   : {self._camera_info_path}\n'
            f'  info service  : {service_name}\n'
            f'  gate topic    : {gate_topic} (initially {gate_state})'
        )

    def _publish_static_transforms(self) -> None:
        """Publish the mounting and optical transforms once with latched TF QoS."""
        self._static_tf_broadcaster = None
        if not self.get_parameter('publish_static_tf').value:
            return

        parent = str(self.get_parameter('drone_frame_id').value).strip()
        parent = parent or self.get_namespace().strip('/') or 'base_link'
        camera = str(self.get_parameter('camera_link_frame').value).strip()
        frames = (parent, camera, self._frame_id)
        if any(not frame or frame.startswith('/') for frame in frames) or len(set(frames)) != 3:
            raise ValueError('Static TF frames must be nonempty, distinct, and have no leading slash')

        xyz = [float(self.get_parameter(f'camera_{axis}').value) for axis in ('x', 'y', 'z')]
        rpy = [float(self.get_parameter(f'camera_{axis}').value) for axis in ('roll', 'pitch', 'yaw')]
        if not all(math.isfinite(value) for value in xyz + rpy):
            raise ValueError('Camera mounting translation and rotation must be finite')

        stamp = self.get_clock().now().to_msg()
        mount = self._make_static_transform(parent, camera, xyz, rpy)
        optical = self._make_static_transform(
            camera, self._frame_id, (0.0, 0.0, 0.0), (-math.pi / 2, 0.0, -math.pi / 2),
        )
        mount.header.stamp = stamp
        optical.header.stamp = stamp
        self._static_tf_broadcaster = StaticTransformBroadcaster(self)
        self._static_tf_broadcaster.sendTransform([mount, optical])
        self.get_logger().info(f'Static camera TF: {parent} -> {camera} -> {self._frame_id}')

    @staticmethod
    def _make_static_transform(parent, child, xyz, rpy) -> TransformStamped:
        """Build a transform using fixed-axis roll, pitch, yaw in radians."""
        transform = TransformStamped()
        transform.header.frame_id = parent
        transform.child_frame_id = child
        transform.transform.translation.x = float(xyz[0])
        transform.transform.translation.y = float(xyz[1])
        transform.transform.translation.z = float(xyz[2])
        roll, pitch, yaw = rpy
        cr, sr = math.cos(roll / 2), math.sin(roll / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        rotation = transform.transform.rotation
        rotation.x = sr * cp * cy - cr * sp * sy
        rotation.y = cr * sp * cy + sr * cp * sy
        rotation.z = cr * cp * sy - sr * sp * cy
        rotation.w = cr * cp * cy + sr * sp * sy
        return transform

    @staticmethod
    def _resolve_camera_info_path(url: str) -> Path | None:
        """Convert a local path or file URL to an expanded absolute path."""
        if not url:
            return None
        parsed = urlparse(url)
        if parsed.scheme and parsed.scheme != 'file':
            raise ValueError('camera_info_url must be a local path or file:// URL')
        raw_path = unquote(parsed.path) if parsed.scheme == 'file' else url
        return Path(raw_path).expanduser().resolve()

    @staticmethod
    def _matrix_data(document: dict, key: str, length: int) -> list[float]:
        """Read and validate a matrix data array from calibration YAML."""
        matrix = document.get(key, {})
        data = matrix.get('data') if isinstance(matrix, dict) else None
        if not isinstance(data, list) or len(data) != length:
            raise ValueError(f'{key}.data must contain {length} values')
        return [float(value) for value in data]

    def _load_camera_info(self) -> CameraInfo | None:
        """Load standard ROS camera calibration YAML, if it exists."""
        path = self._camera_info_path
        if path is None or not path.is_file():
            if path is not None:
                self.get_logger().warning(
                    f'Calibration file {path} does not exist; publishing uncalibrated CameraInfo.'
                )
            return None
        try:
            with path.open('r', encoding='utf-8') as stream:
                document = yaml.safe_load(stream) or {}
            info = CameraInfo()
            info.header.frame_id = self._frame_id
            info.width = int(document['image_width'])
            info.height = int(document['image_height'])
            info.distortion_model = str(document.get('distortion_model', 'plumb_bob'))
            distortion = document.get('distortion_coefficients', {})
            distortion_data = distortion.get('data') if isinstance(distortion, dict) else None
            if not isinstance(distortion_data, list):
                raise ValueError('distortion_coefficients.data must be a list')
            info.d = [float(value) for value in distortion_data]
            info.k = self._matrix_data(document, 'camera_matrix', 9)
            info.r = self._matrix_data(document, 'rectification_matrix', 9)
            info.p = self._matrix_data(document, 'projection_matrix', 12)
        except (OSError, TypeError, ValueError, KeyError, yaml.YAMLError) as exc:
            self.get_logger().error(
                f'Failed to load calibration file {path}: {exc}; publishing uncalibrated CameraInfo.'
            )
            return None
        self.get_logger().info(f'Loaded camera calibration from {path}.')
        return info

    def _save_camera_info(self, info: CameraInfo) -> None:
        """Write CameraInfo in the standard ROS camera calibration YAML format."""
        if self._camera_info_path is None:
            raise ValueError('camera_info_url is empty; calibration cannot be saved')
        document = {
            'image_width': int(info.width),
            'image_height': int(info.height),
            'camera_name': self._camera_name,
            'camera_matrix': {
                'rows': 3, 'cols': 3, 'data': [float(value) for value in info.k]
            },
            'distortion_model': info.distortion_model,
            'distortion_coefficients': {
                'rows': 1,
                'cols': len(info.d),
                'data': [float(value) for value in info.d],
            },
            'rectification_matrix': {
                'rows': 3, 'cols': 3, 'data': [float(value) for value in info.r]
            },
            'projection_matrix': {
                'rows': 3, 'cols': 4, 'data': [float(value) for value in info.p]
            },
        }
        self._camera_info_path.parent.mkdir(parents=True, exist_ok=True)
        temporary_path = self._camera_info_path.with_suffix(
            self._camera_info_path.suffix + '.tmp'
        )
        with temporary_path.open('w', encoding='utf-8') as stream:
            yaml.safe_dump(document, stream, sort_keys=False)
        temporary_path.replace(self._camera_info_path)

    def _set_camera_info_callback(self, request, response):
        """Store calibration supplied by camera_calibration for matching frames."""
        info = request.camera_info
        if info.width <= 0 or info.height <= 0:
            response.success = False
            response.status_message = 'Calibration image dimensions must be positive.'
            return response
        info.header.frame_id = self._frame_id
        try:
            self._save_camera_info(info)
        except (OSError, TypeError, ValueError, yaml.YAMLError) as exc:
            response.success = False
            response.status_message = f'Failed to save calibration: {exc}'
            self.get_logger().error(response.status_message)
            return response
        with self._camera_info_lock:
            self._camera_info = info
        response.success = True
        response.status_message = f'Calibration saved to {self._camera_info_path}'
        self.get_logger().info(response.status_message)
        return response

    def _init_camera(self, camera_index: int, fps: float):
        """Open camera backend — picamera2 preferred, OpenCV fallback."""
        if _PICAMERA2_AVAILABLE:
            cam = Picamera2(camera_num=camera_index)
            config = cam.create_preview_configuration(
                main={'size': (self._width, self._height), 'format': 'RGB888'}
            )
            cam.configure(config)
            cam.start()
            if hasattr(cam, 'set_controls'):
                try:
                    cam.set_controls({'FrameRate': float(fps)})
                except Exception:  # noqa: B902
                    self.get_logger().warning(
                        'PiCameraNode: failed to set picamera2 frame rate control.'
                    )
            self.get_logger().info(
                f'PiCameraNode: using picamera2 backend with camera index {camera_index}.'
            )
            return cam

        self.get_logger().warning(
            'picamera2 not available — falling back to OpenCV VideoCapture.'
        )
        cap = cv2.VideoCapture(camera_index)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self._width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self._height)
        cap.set(cv2.CAP_PROP_FPS, float(fps))
        if not cap.isOpened():
            self.get_logger().error(
                f'PiCameraNode: OpenCV failed to open camera index {camera_index}.'
            )
        else:
            self.get_logger().info(
                f'PiCameraNode: using OpenCV backend with camera index {camera_index}.'
            )
        return cap

    def _build_camera_info(self, width: int, height: int) -> CameraInfo:
        """Return CameraInfo with the ROS uncalibrated marker of K[0] == 0."""
        info = CameraInfo()
        info.header.frame_id = self._frame_id
        info.width = width
        info.height = height
        return info

    def _gate_callback(self, msg: Bool) -> None:
        """Open or close the sensor gate."""
        with self._gate_lock:
            if msg.data != self._gate_open:
                state = 'open' if msg.data else 'closed'
                self.get_logger().info(f'PiCameraNode: sensor gate {state}.')
            self._gate_open = msg.data

    def _is_gate_open(self) -> bool:
        """Return the current sensor gate state."""
        with self._gate_lock:
            return self._gate_open

    def _capture_frame(self) -> tuple[np.ndarray, Time] | None:
        """Capture one frame; returns BGR numpy array and timestamp or None on failure."""
        if _PICAMERA2_AVAILABLE and isinstance(self._camera, Picamera2):
            # Picamera2's RGB888 format is stored in BGR byte order.
            frame = self._camera.capture_array()
            if frame is None:
                self.get_logger().warning(
                    'PiCameraNode: failed to capture frame from picamera2.', throttle_duration_sec=5.0
                )
                return None
            return frame, self.get_clock().now().to_msg()

        ret, frame = self._camera.read()
        if not ret:
            self.get_logger().warning(
                'PiCameraNode: failed to read frame from OpenCV capture.', throttle_duration_sec=5.0
            )
            return None
        return frame, self.get_clock().now().to_msg()

    def _encode_compressed_image(self, frame: np.ndarray) -> CompressedImage | None:
        """Encode a frame as a CompressedImage using the configured format."""
        format_name = self._compressed_format

        ext = f'.{format_name}'
        encode_params = []
        if format_name == 'jpg':
            quality = max(1, min(100, self._jpeg_quality))
            encode_params = [cv2.IMWRITE_JPEG_QUALITY, quality]

        success, encoded = cv2.imencode(ext, frame, encode_params)
        if not success:
            self.get_logger().warning(
                f'PiCameraNode: failed to encode compressed image as {format_name}.', throttle_duration_sec=5.0
            )
            return None

        img_msg = CompressedImage()
        codec = 'jpeg' if format_name == 'jpg' else format_name
        img_msg.format = f'{self._encoding}; {codec} compressed bgr8'
        img_msg.data = encoded.tobytes()
        return img_msg

    def _publish_frame(self, frame: np.ndarray, timestamp: Time) -> bool:
        """Publish one captured frame and matching CameraInfo."""
        if self._publish_compressed:
            img_msg = self._encode_compressed_image(frame)
            if img_msg is None:
                return False
        else:
            img_msg = bgr8_to_image(frame)
        img_msg.header.stamp = timestamp
        img_msg.header.frame_id = self._frame_id

        self._image_pub.publish(img_msg)

        with self._camera_info_lock:
            height, width = frame.shape[:2]
            info = self._camera_info
            if info is not None and (info.width, info.height) != (width, height):
                self.get_logger().warning(
                    f'Calibration is for {info.width}x{info.height}, but the camera is '
                    f'publishing {width}x{height}. Publishing uncalibrated CameraInfo.',
                    throttle_duration_sec=5.0,
                )
                info = None
            if info is None:
                info = self._uncalibrated_camera_info
                if info is None or (info.width, info.height) != (width, height):
                    info = self._build_camera_info(width, height)
                    self._uncalibrated_camera_info = info
            info.header.stamp = timestamp
            self._info_pub.publish(info)
        return True

    def _run_loop(self) -> None:
        """Capture and publish at the target rate while the gate is open."""
        while not self._stop_event.is_set():
            loop_start = time.monotonic()

            if self._is_gate_open():
                try:
                    data_frame = self._capture_frame()
                    if data_frame is not None:
                        self._publish_frame(*data_frame)
                except (cv2.error, OSError, RuntimeError, TypeError, ValueError) as exc:
                    self.get_logger().error(
                        f'Camera frame failed, retrying next frame: {exc}',
                        throttle_duration_sec=5.0,
                    )

            elapsed = time.monotonic() - loop_start
            remaining = self._publish_period - elapsed
            if remaining > 0:
                self._stop_event.wait(remaining)

    def destroy_node(self) -> None:
        """Release camera resources and stop the worker thread on shutdown."""
        self._stop_event.set()
        self._worker_thread.join(timeout=1.0)

        if _PICAMERA2_AVAILABLE and isinstance(self._camera, Picamera2):
            self._camera.stop()
            self._camera.close()
        elif hasattr(self._camera, 'release'):
            self._camera.release()
        super().destroy_node()


def main(args=None):
    """Run the Pi camera node."""
    rclpy.init(args=args)
    node = PiCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
