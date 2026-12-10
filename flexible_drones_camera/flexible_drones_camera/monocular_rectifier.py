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

"""CPU rectification for a full-frame monocular image stream."""

import cv2
import numpy as np
from sensor_msgs.msg import CameraInfo


class MonocularRectifier:
    """Rectify images and cache maps for the current camera calibration."""

    def __init__(self):
        self._calibration = None
        self._maps = None
        self._rectified_matrix = None

    def rectify(self, frame: np.ndarray, info: CameraInfo) -> tuple[np.ndarray, CameraInfo]:
        """Return a rectified image and its zero-distortion camera model."""
        height, width = frame.shape[:2]
        if (width, height) != (info.width, info.height):
            raise ValueError('CameraInfo dimensions differ from the decoded frame')
        roi = info.roi
        if (info.binning_x > 1 or info.binning_y > 1 or roi.x_offset or roi.y_offset
                or (roi.width, roi.height) not in ((0, 0), (width, height))):
            raise ValueError('Rectification requires a full-frame, unbinned camera image')

        calibration = (
            width, height, info.distortion_model, tuple(info.k), tuple(info.d),
            tuple(info.r), tuple(info.p),
        )
        if calibration != self._calibration:
            self._maps, self._rectified_matrix = self._build_maps(calibration)
            self._calibration = calibration

        rectified = cv2.remap(frame, *self._maps, cv2.INTER_LINEAR)
        matrix = self._rectified_matrix
        rectified_info = CameraInfo(
            header=info.header,
            width=width,
            height=height,
            distortion_model='plumb_bob',
            d=[0.0] * 5,
            k=matrix.ravel().tolist(),
            r=np.eye(3).ravel().tolist(),
            p=np.column_stack((matrix, np.zeros(3))).ravel().tolist(),
        )
        return rectified, rectified_info

    @staticmethod
    def _build_maps(calibration):
        """Build OpenCV remap tables and the intrinsics of the output image."""
        width, height, model, k, d, r, p = calibration
        if not np.isfinite((*k, *d, *r, *p)).all():
            raise ValueError('CameraInfo contains non-finite calibration values')
        if k[0] <= 0.0 or k[4] <= 0.0 or k[6:] != (0.0, 0.0, 1.0):
            raise ValueError('CameraInfo has no usable intrinsic matrix')

        identity = np.eye(3)
        if any(r) and not np.allclose(r, identity.ravel()):
            raise ValueError('A rotated rectification requires a separate optical frame')
        camera_matrix = np.array(k).reshape(3, 3)
        rectified_matrix = camera_matrix
        if any(p):
            projection = np.array(p).reshape(3, 4)
            rectified_matrix = projection[:, :3]
            if (np.any(projection[:, 3]) or p[0] <= 0.0 or p[5] <= 0.0
                    or not np.array_equal(rectified_matrix[2], identity[2])):
                raise ValueError('CameraInfo projection is not a usable monocular projection')

        if model == 'equidistant' and len(d) == 4:
            build_maps = cv2.fisheye.initUndistortRectifyMap
        elif ((model == 'plumb_bob' and len(d) in (0, 4, 5))
              or (model == 'rational_polynomial' and len(d) in (8, 12, 14))
              or (not model and not d)):
            build_maps = cv2.initUndistortRectifyMap
        else:
            raise ValueError(f'Unsupported distortion model or coefficient count: {model!r}, {len(d)}')
        maps = build_maps(
            camera_matrix, np.array(d), identity, rectified_matrix, (width, height), cv2.CV_32FC1
        )
        return maps, rectified_matrix
