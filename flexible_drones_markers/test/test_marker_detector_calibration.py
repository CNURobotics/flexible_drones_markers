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

"""Tests for marker detector camera calibration handling."""

from unittest.mock import Mock, patch

from flexible_drones_markers.detection.aruco_detector import ArucoDetector
from flexible_drones_markers.detection.marker_detector_node import (
    _resolve_camera_info_topic,
    MarkerDetectorNode,
)
import numpy as np
import pytest
from rclpy.context import Context
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, Image


class _Logger:

    def __init__(self):
        self.messages = []

    def info(self, message, **kwargs):
        self.messages.append(message)

    def warning(self, message, **kwargs):
        self.messages.append(message)


def _camera_info():
    info = CameraInfo(distortion_model='plumb_bob')
    info.k = [381.36, 0.0, 320.0, 0.0, 381.36, 240.0, 0.0, 0.0, 1.0]
    info.d = [0.1, -0.2, 0.01, 0.02, 0.0]
    return info


def test_camera_info_topic_defaults_to_image_sibling():
    assert _resolve_camera_info_topic('image_raw', '') == 'camera_info'
    assert _resolve_camera_info_topic('camera/image_raw', '') == 'camera/camera_info'
    assert _resolve_camera_info_topic(
        'camera/image_raw/compressed', ''
    ) == 'camera/camera_info'
    assert _resolve_camera_info_topic('image_raw', 'calibration') == 'calibration'


def test_aruco_uses_camera_info_calibration():
    detector = ArucoDetector()
    detector.update_camera_info(_camera_info())

    np.testing.assert_allclose(detector._camera_matrix, np.array(_camera_info().k).reshape(3, 3))
    np.testing.assert_allclose(detector._dist_coeffs.ravel(), _camera_info().d)


def test_uncalibrated_camera_info_replaces_previous_calibration():
    detector = ArucoDetector()
    detector.update_camera_info(_camera_info())
    detector.update_camera_info(CameraInfo(width=320, height=240))

    np.testing.assert_array_equal(
        detector._camera_matrix, [[320.0, 0.0, 160.0], [0.0, 320.0, 120.0], [0.0, 0.0, 1.0]]
    )
    np.testing.assert_array_equal(detector._dist_coeffs.ravel(), [0.0] * 5)


def test_node_accepts_float_camera_matrix_override():
    matrix = [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0]
    context = Context()
    context.init(args=['--ros-args', '--disable-external-lib-logs'])
    try:
        node = MarkerDetectorNode(
            context=context, parameter_overrides=[Parameter('camera_matrix', value=matrix)]
        )
        try:
            np.testing.assert_allclose(node._detector._camera_matrix, np.array(matrix).reshape(3, 3))
        finally:
            node.destroy_node()
    finally:
        context.shutdown()


def test_auto_source_preserves_parameter_calibration():
    detector = ArucoDetector()
    parameter_matrix = [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0]
    detector.setup(
        _Logger(),
        {
            'calibration_source': 'auto',
            'camera_matrix': parameter_matrix,
            'dist_coeffs': [0.0, 0.0, 0.0, 0.0, 0.0],
        },
    )

    detector.update_camera_info(_camera_info())

    np.testing.assert_allclose(
        detector._camera_matrix, np.array(parameter_matrix).reshape(3, 3)
    )


def test_camera_info_source_overrides_parameter_calibration():
    detector = ArucoDetector()
    logger = _Logger()
    detector.setup(
        logger,
        {
            'calibration_source': 'camera_info',
            'camera_matrix': [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0],
            'dist_coeffs': [0.0, 0.0, 0.0, 0.0, 0.0],
        },
    )

    detector.update_camera_info(_camera_info())

    np.testing.assert_allclose(
        detector._camera_matrix, np.array(_camera_info().k).reshape(3, 3)
    )
    assert 'using calibration from CameraInfo' in logger.messages[-1]


def test_parameters_source_does_not_log_waiting_for_camera_info():
    detector = ArucoDetector()
    logger = _Logger()
    detector.setup(
        logger,
        {
            'calibration_source': 'parameters',
            'camera_matrix': [],
            'dist_coeffs': [0.0, 0.0, 0.0, 0.0, 0.0],
        },
    )

    detector._log_rough_calibration()

    assert 'camera_matrix parameter unavailable' in logger.messages[-1]
    assert 'CameraInfo' not in logger.messages[-1]


def test_camera_info_applies_roi_and_binning_to_intrinsics():
    detector = ArucoDetector()
    camera_info = _camera_info()
    camera_info.width = 640
    camera_info.height = 480
    camera_info.binning_x = 2
    camera_info.binning_y = 2
    camera_info.roi.x_offset = 20
    camera_info.roi.y_offset = 10
    camera_info.roi.width = 320
    camera_info.roi.height = 240

    detector.update_camera_info(camera_info)

    assert detector._camera_matrix[0, 0] == pytest.approx(190.68)
    assert detector._camera_matrix[1, 1] == pytest.approx(190.68)
    assert detector._camera_matrix[0, 2] == pytest.approx(150.0)
    assert detector._camera_matrix[1, 2] == pytest.approx(115.0)


def test_aruco_rejects_unsupported_distortion_length():
    detector = ArucoDetector()
    camera_info = _camera_info()
    camera_info.d = [0.0, 0.0, 0.0]

    detector.update_camera_info(camera_info)

    assert detector._camera_matrix is None


def test_apriltag_caches_undistortion_maps(monkeypatch):
    pytest.importorskip('dt_apriltags')
    from flexible_drones_markers.detection.apriltag_detector import AprilTagDetector

    detector = AprilTagDetector()
    detector.update_camera_info(_camera_info())
    calls = []

    def init_maps(*args):
        calls.append(args)
        shape = (args[4][1], args[4][0])
        return np.zeros(shape, np.float32), np.zeros(shape, np.float32)

    monkeypatch.setattr('cv2.initUndistortRectifyMap', init_maps)
    monkeypatch.setattr('cv2.remap', lambda image, *args: image)
    image = np.zeros((24, 32), np.uint8)

    detector._undistort_image(image)
    info = _camera_info()
    info.header.stamp.sec = 1
    detector.update_camera_info(info)
    detector._undistort_image(image)
    assert len(calls) == 1

    info.k[0] += 1.0
    detector.update_camera_info(info)
    detector._undistort_image(image)
    assert len(calls) == 2
    info.d[0] += 0.1
    detector.update_camera_info(info)
    detector._undistort_image(image)
    assert len(calls) == 3
    detector._undistort_image(image[:12])
    assert len(calls) == 4


def test_apriltag_uses_camera_info_calibration():
    pytest.importorskip('dt_apriltags')
    from flexible_drones_markers.detection.apriltag_detector import AprilTagDetector

    detector = AprilTagDetector()
    detector.update_camera_info(_camera_info())

    np.testing.assert_allclose(detector._camera_matrix, np.array(_camera_info().k).reshape(3, 3))


@pytest.mark.parametrize('ids', [[42, 7], [[42], [7]]])
def test_aruco_accepts_flat_and_column_ids(ids):
    detector = ArucoDetector()
    detector.setup(_Logger(), {})
    detector._detector = Mock()
    square = np.array([[4, 4], [12, 4], [12, 12], [4, 12]], dtype=np.float32)
    detector._detector.detectMarkers.return_value = (
        [square, square + 14], np.asarray(ids, dtype=np.int32), []
    )
    image = Image(height=32, width=32, encoding='bgr8', step=96, data=bytes(32 * 96))
    assert [marker_id for marker_id, _ in detector.detect(image)] == ['42', '7']


@pytest.mark.parametrize('backend', ['aruco', 'apriltag'])
def test_detector_recovers_after_conversion_error(backend):
    if backend == 'apriltag':
        pytest.importorskip('dt_apriltags')
        from flexible_drones_markers.detection.apriltag_detector import AprilTagDetector

        detector = AprilTagDetector()
        detect = Mock(return_value=[])
        detector._detector = Mock(detect=detect)
    else:
        detector = ArucoDetector()
        detect = Mock(return_value=([], None, []))
        detector._detector = Mock(detectMarkers=detect)
    detector._logger = _Logger()
    detector.update_camera_info(_camera_info())
    image = Image(height=24, width=32, encoding='mono8', step=32, data=bytes(24 * 32))
    with patch(f'{detector.__module__}.image_to_bgr8', side_effect=RuntimeError('decode error')):
        assert detector.detect(image) == []
    assert 'decode error' in detector._logger.messages[-1]
    detect.assert_not_called()
    assert detector.detect(image) == []
    detect.assert_called_once()


@pytest.mark.parametrize('backend', ['aruco', 'apriltag'])
def test_unsupported_camera_model_preserves_ids_and_recovers(backend):
    if backend == 'apriltag':
        pytest.importorskip('dt_apriltags')
        from flexible_drones_markers.detection.apriltag_detector import AprilTagDetector

        detector = AprilTagDetector()
        tag = Mock(tag_id=7, pose_t=np.ones((3, 1)), pose_R=np.eye(3))
        detector._detector = Mock()
        detector._detector.detect.return_value = [tag]
    else:
        detector = ArucoDetector()
        detector._detector = Mock()
        square = np.array([[4, 4], [12, 4], [12, 12], [4, 12]], dtype=np.float32)
        detector._detector.detectMarkers.return_value = ([square], np.array([7]), [])
    detector._logger = _Logger()
    image = Image(height=24, width=32, encoding='mono8', step=32, data=bytes(24 * 32))
    detector.update_camera_info(_camera_info())
    info = _camera_info()
    info.distortion_model = 'equidistant'
    info.d = [0.1, 0.2, 0.3, 0.4]
    detector.update_camera_info(info)
    assert 'equidistant' in detector._logger.messages[-1]
    with patch('cv2.solvePnP') as solve, patch('cv2.initUndistortRectifyMap') as maps:
        assert detector.detect(image) == [('7', None)]
        solve.assert_not_called()
        maps.assert_not_called()
    if backend == 'apriltag':
        assert detector._detector.detect.call_args.kwargs['estimate_tag_pose'] is False
    detector.update_camera_info(_camera_info())
    assert detector.detect(image)[0][1] is not None
