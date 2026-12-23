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

"""AprilTag marker detector — implementation using dt-apriltags."""

from __future__ import annotations

from typing import Optional

import cv2
from dt_apriltags import Detector as _AprilTagDetector
from flexible_drones_camera.image_conversion import image_to_bgr8
from geometry_msgs.msg import PoseStamped
import numpy as np
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from .marker_detector_base import MarkerDetectorBase
from .rotation_utils import rotation_matrix_to_quaternion


class AprilTagDetector(MarkerDetectorBase):
    """
    AprilTag marker detector using dt-apriltags.

    Detects AprilTags in each image frame, estimates their pose in the
    camera optical frame, and returns all detected tags' IDs and poses.

    Detector-specific parameters:

    - ``family``        : AprilTag family name. (default: 'tag36h11')
    - ``tag_size``      : Physical side length of the tag in metres.
                          (default: 0.25)
    - ``camera_matrix`` : Flattened 3x3 camera intrinsic matrix (9 floats).
                          Empty list uses a rough estimate from image size.
                          (default: [])
    """

    def __init__(self):
        """Initialize AprilTag detector (configuration applied in setup())."""
        super().__init__()
        self._detector = None
        self._tag_size = 0.25
        self._camera_matrix: Optional[np.ndarray] = None
        self._dist_coeffs: np.ndarray = np.zeros((5, 1), dtype=np.float64)
        self._undistort_maps: tuple[np.ndarray, np.ndarray] | None = None
        self._undistort_shape: tuple[int, int] | None = None
        self._family = 'tag36h11'

    def declare_parameters(self) -> list[tuple]:
        """Return AprilTag-specific parameter declarations."""
        return [
            *super().declare_parameters(),
            ('family', 'tag36h11'),
            ('tag_size', 0.25),
            ('camera_matrix', []),
            ('dist_coeffs', [0.0, 0.0, 0.0, 0.0, 0.0]),
        ]

    def setup(self, logger, params: dict) -> None:
        """Configure AprilTag family and intrinsics from node parameters."""
        super().setup(logger, params)

        self._family = str(params.get('family', 'tag36h11'))
        self._tag_size = float(params.get('tag_size', 0.25))

        self._detector = _AprilTagDetector(families=self._family)

        (
            self._camera_matrix,
            self._dist_coeffs,
            calibration_source,
        ) = self._parameter_calibration(params)

        logger.info(
            f'AprilTagDetector ready. family={self._family}, '
            f'tag_size={self._tag_size} m, '
            f'calibration={calibration_source}'
        )

    def update_camera_info(self, camera_info: CameraInfo) -> None:
        """Use the camera model published alongside the image stream."""
        calibration = self._camera_info_calibration(camera_info)
        if calibration is None:
            return
        matrix, distortion = calibration
        if (np.array_equal(matrix, self._camera_matrix)
                and np.array_equal(distortion, self._dist_coeffs)):
            return
        self._camera_matrix, self._dist_coeffs = matrix, distortion
        self._undistort_maps = None
        self._undistort_shape = None

    def _undistort_image(self, image: np.ndarray) -> np.ndarray:
        """Undistort an image using remap tables cached per calibration and shape."""
        if not self._dist_coeffs.size or not np.any(self._dist_coeffs):
            return image
        shape = image.shape[:2]
        if self._undistort_maps is None or self._undistort_shape != shape:
            height, width = shape
            self._undistort_maps = cv2.initUndistortRectifyMap(
                self._camera_matrix,
                self._dist_coeffs,
                None,
                self._camera_matrix,
                (width, height),
                cv2.CV_32FC1,
            )
            self._undistort_shape = shape
        return cv2.remap(
            image,
            self._undistort_maps[0],
            self._undistort_maps[1],
            cv2.INTER_LINEAR,
        )

    def detect(self, image_msg: Image | CompressedImage) -> list[tuple[str, PoseStamped | None]]:
        """
        Detect all AprilTags in the image.

        :param image_msg: Incoming ``sensor_msgs/Image`` or
                          ``sensor_msgs/CompressedImage``.
        :returns: list of ``(marker_id_str, pose_in_camera)`` tuples,
                  empty list if none detected.
        """
        try:
            frame = image_to_bgr8(image_msg)
        except Exception as exc:  # noqa: B902
            if self._logger:
                self._logger.warning(f'AprilTagDetector: image conversion error: {exc}')
            return []

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if self._pose_blocked:
            detections = self._detector.detect(gray, estimate_tag_pose=False)
            return [(str(det.tag_id), None) for det in detections]
        h, w = gray.shape

        if self._camera_matrix is None:
            self._camera_matrix = self._estimate_camera_matrix(h, w)
            self._log_rough_calibration()

        gray = self._undistort_image(gray)

        fx = self._camera_matrix[0, 0]
        fy = self._camera_matrix[1, 1]
        cx = self._camera_matrix[0, 2]
        cy = self._camera_matrix[1, 2]

        detections = self._detector.detect(
            gray,
            estimate_tag_pose=True,
            camera_params=(fx, fy, cx, cy),
            tag_size=self._tag_size,
        )

        results: list[tuple[str, PoseStamped | None]] = []
        for det in detections:
            pose = PoseStamped()
            pose.header.stamp = image_msg.header.stamp
            pose.header.frame_id = image_msg.header.frame_id

            tvec = det.pose_t.flatten()
            pose.pose.position.x = float(tvec[0])
            pose.pose.position.y = float(tvec[1])
            pose.pose.position.z = float(tvec[2])

            x, y, z, w_ = rotation_matrix_to_quaternion(det.pose_R)
            pose.pose.orientation.x = x
            pose.pose.orientation.y = y
            pose.pose.orientation.z = z
            pose.pose.orientation.w = w_

            results.append((str(det.tag_id), pose))

        return results
