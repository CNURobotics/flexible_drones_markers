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

"""Abstract base class for marker detectors."""

from __future__ import annotations

from abc import ABC, abstractmethod

from geometry_msgs.msg import PoseStamped
from image_geometry import PinholeCameraModel
import numpy as np
from sensor_msgs.msg import CameraInfo, CompressedImage, Image


_UNKNOWN = 'unknown'
_OPENCV_DISTORTION_LENGTHS = frozenset((0, 4, 5, 8, 12, 14))


class MarkerDetectorBase(ABC):
    """
    Abstract base for all marker detector backends.

    Subclass this to add support for a new marker type (ArUco, AprilTag,
    QR code, etc.).  The owning MarkerDetectorNode calls :meth:`detect` on
    every incoming image and handles TF transforms, topic publishing, and
    logging — the subclass only needs to implement detection and pose
    estimation in the camera frame.

    Parameters passed from the node are available via :attr:`params`.
    The node logger is available via :attr:`logger` after :meth:`setup` is
    called.
    """

    UNKNOWN = _UNKNOWN

    def __init__(self):
        """Initialize with no logger; logger is injected by the node via setup()."""
        self._logger = None
        self._params: dict = {}
        self._calibration_source = 'auto'
        self._accept_camera_info = True
        self._camera_info_applied = False
        self._pose_blocked = False

    def setup(self, logger, params: dict) -> None:
        """
        Inject node logger and parameter dict before first use.

        :param logger: rclpy logger from the owning node.
        :param params: dict of detector-specific parameters declared and read
                       by the node.
        """
        self._logger = logger
        self._params = params
        source = str(params.get('calibration_source', 'auto')).lower()
        if source not in ('auto', 'camera_info', 'parameters'):
            logger.warning(
                f'{type(self).__name__}: invalid calibration_source "{source}"; '
                'using "auto".'
            )
            source = 'auto'
        self._calibration_source = source

    @property
    def logger(self):
        """Return the node logger."""
        return self._logger

    @property
    def params(self) -> dict:
        """Return the parameter dict provided by the node."""
        return self._params

    @abstractmethod
    def detect(self, image_msg: Image | CompressedImage) -> list[tuple[str, PoseStamped | None]]:
        """
        Detect all markers in the given image.

        :param image_msg: Incoming ``sensor_msgs/Image`` or
                          ``sensor_msgs/CompressedImage`` from the camera node.
        :returns: A list of ``(marker_id, pose_in_camera)`` tuples, one per
                  detected marker. Empty list when no markers are found.

                  - ``marker_id`` is the detected marker identifier as a plain
                    string (e.g. ``'42'`` for ArUco ID 42).
                  - ``pose_in_camera`` is a ``geometry_msgs/PoseStamped``
                    with ``header.frame_id`` set to the camera optical frame
                    and ``header.stamp`` matching the image stamp, or ``None`` when
                    only the ID is available.
        """
        raise NotImplementedError

    def declare_parameters(self) -> list[tuple]:
        """
        Return a list of (name, default_value) pairs for node parameter declaration.

        Override in subclasses to add detector-specific ROS parameters that the
        owning node will declare and pass back through :meth:`setup`.

        :returns: List of ``(name, default_value)`` tuples, e.g.
                  ``[('marker_length', 0.186), ('dictionary', 'DICT_4X4_50')]``.
        """
        return [('calibration_source', 'auto')]

    def update_camera_info(self, camera_info: CameraInfo) -> None:
        """Update calibration from a ``sensor_msgs/CameraInfo`` message."""

    def _resolve_parameter_calibration(
        self, params: dict
    ) -> tuple[np.ndarray | None, np.ndarray]:
        """Parse camera_matrix/dist_coeffs parameters without changing state."""
        matrix = self._parse_camera_matrix(params.get('camera_matrix', []))
        distortion = self._parse_distortion(
            params.get('dist_coeffs', [0.0, 0.0, 0.0, 0.0, 0.0])
        )
        if distortion is None:
            distortion = np.zeros((5, 1), dtype=np.float64)
        return matrix, distortion

    def _parameter_calibration(
        self, params: dict
    ) -> tuple[np.ndarray | None, np.ndarray, str]:
        """Parse parameter calibration and resolve the selected source."""
        matrix, distortion = self._resolve_parameter_calibration(params)
        self._accept_camera_info = (
            self._calibration_source == 'camera_info'
            or (self._calibration_source == 'auto' and matrix is None)
        )
        active_source = 'camera_info' if self._accept_camera_info else 'parameters'
        return matrix, distortion, active_source

    def _camera_info_calibration(
        self, camera_info: CameraInfo
    ) -> tuple[np.ndarray, np.ndarray] | None:
        """Return validated CameraInfo arrays when that source is enabled."""
        if not self._accept_camera_info:
            return None
        model_name = camera_info.distortion_model
        count = len(camera_info.d)
        if not ((model_name == 'plumb_bob' and count in (0, 4, 5))
                or (model_name == 'rational_polynomial' and count in (8, 12, 14))
                or (not model_name and count == 0)):
            # Do not fall back to stale intrinsics or a rough pinhole estimate.
            self._pose_blocked = True
            if self._logger:
                self._logger.warning(
                    f'Unsupported distortion model {model_name!r} with {count} coefficients. '
                    'Publishing IDs only. Use rectified images and matching CameraInfo.',
                    throttle_duration_sec=5.0,
                )
            return None
        if camera_info.k[0] == 0.0 and camera_info.width and camera_info.height:
            matrix, distortion = self._resolve_parameter_calibration(self.params)
            if matrix is None:
                matrix = self._estimate_camera_matrix(camera_info.height, camera_info.width)
                distortion = np.zeros((5, 1), dtype=np.float64)
            self._pose_blocked = False
            return matrix, distortion
        try:
            model = PinholeCameraModel()
            model.from_camera_info(camera_info)
            matrix = self._parse_camera_matrix(
                model.intrinsic_matrix(), log_errors=False
            )
            raw_distortion = model.distortion_coeffs()
            distortion = self._parse_distortion(
                [] if raw_distortion is None else raw_distortion,
                log_errors=False,
            )
        except (TypeError, ValueError):
            matrix = distortion = None
        if matrix is None or distortion is None:
            self._pose_blocked = True
            self._warn_invalid_calibration('CameraInfo')
            return None
        self._pose_blocked = False
        self._log_camera_info_applied()
        return matrix, distortion

    @staticmethod
    def _estimate_camera_matrix(h: int, w: int) -> np.ndarray:
        """Build a rough pinhole camera matrix from image dimensions."""
        fx = fy = max(w, h)
        return np.array(
            [[fx, 0, w / 2.0],
             [0, fy, h / 2.0],
             [0, 0, 1.0]],
            dtype=np.float64,
        )

    def _parse_camera_matrix(
        self, values, *, log_errors: bool = True
    ) -> np.ndarray | None:
        """Convert a valid flattened camera matrix to a 3x3 array."""
        try:
            array = np.asarray(values, dtype=np.float64).reshape(-1)
        except (TypeError, ValueError):
            if log_errors:
                self._warn_invalid_calibration('camera_matrix parameter')
            return None
        valid = (
            array.size == 9
            and np.all(np.isfinite(array))
            and array[0] > 0.0
            and array[4] > 0.0
        )
        if not valid:
            if array.size and log_errors:
                self._warn_invalid_calibration('camera_matrix parameter')
            return None
        return array.reshape(3, 3)

    def _parse_distortion(
        self, values, *, log_errors: bool = True
    ) -> np.ndarray | None:
        """Convert OpenCV-compatible distortion coefficients to a column array."""
        array = np.asarray(values, dtype=np.float64).reshape(-1)
        valid = (
            array.size in _OPENCV_DISTORTION_LENGTHS
            and np.all(np.isfinite(array))
        )
        if not valid:
            if log_errors:
                self._warn_invalid_calibration('dist_coeffs parameter')
            return None
        return array.reshape(-1, 1)

    def _log_rough_calibration(self) -> None:
        """Log why an estimated camera matrix is being used."""
        if not self._logger:
            return
        if self._accept_camera_info:
            reason = 'waiting for CameraInfo'
        else:
            reason = 'camera_matrix parameter unavailable'
        self._logger.info(
            f'{type(self).__name__}: {reason} - using rough estimate.'
        )

    def _log_camera_info_applied(self) -> None:
        """Log the CameraInfo source once when it first becomes active."""
        if self._logger and not self._camera_info_applied:
            self._logger.info(
                f'{type(self).__name__}: using calibration from CameraInfo.'
            )
        self._camera_info_applied = True

    def _warn_invalid_calibration(self, source: str) -> None:
        """Emit a throttled warning for invalid calibration data."""
        if self._logger:
            self._logger.warning(
                f'{type(self).__name__}: ignoring invalid calibration from {source}.',
                throttle_duration_sec=5.0,
            )
