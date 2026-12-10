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

"""ArUco marker detector — stub implementation using OpenCV."""

from __future__ import annotations

from typing import Optional

import cv2
import numpy as np

from cv_bridge import CvBridge

from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from .marker_detector_base import MarkerDetectorBase
from .rotation_utils import rotation_matrix_to_quaternion


_DICT_MAP: dict[str, int] = {
    'DICT_4X4_50': cv2.aruco.DICT_4X4_50,
    'DICT_4X4_100': cv2.aruco.DICT_4X4_100,
    'DICT_4X4_250': cv2.aruco.DICT_4X4_250,
    'DICT_4X4_1000': cv2.aruco.DICT_4X4_1000,
    'DICT_5X5_50': cv2.aruco.DICT_5X5_50,
    'DICT_5X5_100': cv2.aruco.DICT_5X5_100,
    'DICT_5X5_250': cv2.aruco.DICT_5X5_250,
    'DICT_6X6_50': cv2.aruco.DICT_6X6_50,
    'DICT_ARUCO_ORIGINAL': cv2.aruco.DICT_ARUCO_ORIGINAL,
}


def _rvec_tvec_to_pose_stamped(rvec, tvec) -> PoseStamped:
    """Convert OpenCV Rodrigues rotation + translation vectors to a PoseStamped."""
    pose = PoseStamped()

    pose.pose.position.x = float(tvec[0])
    pose.pose.position.y = float(tvec[1])
    pose.pose.position.z = float(tvec[2])

    rot_mat, _ = cv2.Rodrigues(rvec)
    x, y, z, w = rotation_matrix_to_quaternion(rot_mat)

    pose.pose.orientation.x = x
    pose.pose.orientation.y = y
    pose.pose.orientation.z = z
    pose.pose.orientation.w = w
    return pose


class ArucoDetector(MarkerDetectorBase):
    """
    ArUco marker detector using OpenCV's aruco module.

    Detects ArUco markers in each image frame, estimates their pose in the
    camera optical frame, and returns every detected marker's ID and pose.
    When the camera is uncalibrated a default pinhole model is used; provide
    calibrated camera_matrix and dist_coeffs parameters for accurate pose.

    Detector-specific parameters (declared via declare_parameters):

    - ``dictionary``    : ArUco dictionary name.  (default: 'DICT_4X4_50')
    - ``marker_length`` : Physical side length of the marker in metres.
                          (default: 0.186)
    - ``camera_matrix`` : Flattened 3x3 camera intrinsic matrix (9 floats).
                          Empty list uses a rough estimate from image size.
                          (default: [])
    - ``dist_coeffs``   : Distortion coefficients (4 or 5 floats).
                          (default: [0.0, 0.0, 0.0, 0.0, 0.0])
    """

    def __init__(self):
        """Initialize ArUco detector (configuration applied in setup())."""
        super().__init__()
        self._bridge = CvBridge()
        self._aruco_dict = None
        self._detector_params = None
        self._detector = None
        self._marker_length = 0.186
        self._camera_matrix: Optional[np.ndarray] = None
        self._dist_coeffs: np.ndarray = np.zeros((5, 1), dtype=np.float64)

    def declare_parameters(self) -> list[tuple]:
        """Return ArUco-specific parameter declarations."""
        return [
            *super().declare_parameters(),
            ('dictionary', 'DICT_4X4_50'),
            ('marker_length', 0.186),
            ('camera_matrix', []),
            ('dist_coeffs', [0.0, 0.0, 0.0, 0.0, 0.0]),
        ]

    def setup(self, logger, params: dict) -> None:
        """Configure ArUco dictionary and intrinsics from node parameters."""
        super().setup(logger, params)

        dict_name = str(params.get('dictionary', 'DICT_4X4_50'))
        if dict_name not in _DICT_MAP:
            logger.warning(
                f'ArucoDetector: unknown dictionary "{dict_name}", using DICT_4X4_50.'
            )
            dict_name = 'DICT_4X4_50'

        self._aruco_dict = cv2.aruco.getPredefinedDictionary(_DICT_MAP[dict_name])

        if hasattr(cv2.aruco, 'ArucoDetector'):
            self._detector_params = cv2.aruco.DetectorParameters()
            self._detector = cv2.aruco.ArucoDetector(self._aruco_dict, self._detector_params)
        else:
            # OpenCV 4.6 legacy API: DetectorParameters() + detectMarkers()
            self._detector_params = cv2.aruco.DetectorParameters_create()
            self._detector = None

        self._marker_length = float(params.get('marker_length', 0.186))

        (
            self._camera_matrix,
            self._dist_coeffs,
            calibration_source,
        ) = self._parameter_calibration(params)

        logger.info(
            f'ArucoDetector ready. dict={dict_name}, '
            f'marker_length={self._marker_length} m, '
            f'calibration={calibration_source}'
        )

    def update_camera_info(self, camera_info: CameraInfo) -> None:
        """Use the camera model published alongside the image stream."""
        calibration = self._camera_info_calibration(camera_info)
        if calibration is None:
            return
        self._camera_matrix, self._dist_coeffs = calibration

    def detect(self, image_msg: Image | CompressedImage) -> list[tuple[str, PoseStamped]]:
        """
        Detect all ArUco markers in the image.

        :param image_msg: Incoming ``sensor_msgs/Image`` or
                        ``sensor_msgs/CompressedImage``.
        :returns: list of ``(marker_id_str, pose_in_camera)`` tuples,
                empty list if none detected.
        """
        try:
            if isinstance(image_msg, CompressedImage):
                frame = self._bridge.compressed_imgmsg_to_cv2(
                    image_msg, desired_encoding='bgr8'
                )
            else:
                frame = self._bridge.imgmsg_to_cv2(image_msg, desired_encoding='bgr8')
        except Exception as exc:  # noqa: B902
            if self._logger:
                self._logger.warning(f'ArucoDetector: cv_bridge error: {exc}')
            return []

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        if self._detector is not None:
            corners, ids, _ = self._detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self._aruco_dict, parameters=self._detector_params
            )

        if ids is None or len(ids) == 0:
            return []

        h, w = gray.shape
        if self._camera_matrix is None:
            self._camera_matrix = self._estimate_camera_matrix(h, w)
            self._log_rough_calibration()

        obj_pts = np.array(
            [[-self._marker_length / 2, self._marker_length / 2, 0],
             [self._marker_length / 2, self._marker_length / 2, 0],
             [self._marker_length / 2, -self._marker_length / 2, 0],
             [-self._marker_length / 2, -self._marker_length / 2, 0]],
            dtype=np.float64,
        )

        results: list[tuple[str, PoseStamped]] = []
        for i, marker_corners in enumerate(corners):
            img_pts = marker_corners.reshape(4, 2).astype(np.float64)
            success, rvec, tvec = cv2.solvePnP(
                obj_pts, img_pts, self._camera_matrix, self._dist_coeffs
            )
            if not success:
                continue

            marker_id = str(int(ids[i][0]))
            pose = _rvec_tvec_to_pose_stamped(rvec.flatten(), tvec.flatten())
            pose.header.stamp = image_msg.header.stamp
            pose.header.frame_id = image_msg.header.frame_id

            results.append((marker_id, pose))

        return results
