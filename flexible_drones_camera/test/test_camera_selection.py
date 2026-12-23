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

"""Verify camera selection and startup logging without camera hardware."""

from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock, patch

from builtin_interfaces.msg import Time
import cv2
from flexible_drones_camera.pi_camera_node import _compressed_format, PiCameraNode
import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo


@pytest.mark.parametrize('camera_index', [0, 1])
@pytest.mark.parametrize('picamera_available', [True, False])
def test_camera_selection(camera_index, picamera_available):
    """Honor the requested index and report it for either capture backend."""
    logger = Mock()
    node = SimpleNamespace(_width=640, _height=480, get_logger=lambda: logger)
    module = 'flexible_drones_camera.pi_camera_node'
    with patch(f'{module}._PICAMERA2_AVAILABLE', picamera_available), \
            patch(f'{module}.Picamera2', create=True) as picamera, \
            patch(f'{module}.cv2.VideoCapture') as video_capture:
        camera = PiCameraNode._init_camera(node, camera_index, 30.0)
        if picamera_available:
            picamera.assert_called_once_with(camera_num=camera_index)
            video_capture.assert_not_called()
            assert camera is picamera.return_value
            camera.configure.assert_called_once()
            camera.start.assert_called_once()
            backend = 'picamera2'
        else:
            video_capture.assert_called_once_with(camera_index)
            picamera.assert_not_called()
            assert camera is video_capture.return_value
            backend = 'OpenCV'
        logger.info.assert_called_once_with(
            f'PiCameraNode: using {backend} backend with camera index {camera_index}.'
        )


def test_picamera_rgb888_preserves_bgr_pixels():
    pixels = np.array([[[10, 20, 30]]], dtype=np.uint8)
    timestamp = Time(sec=1)

    class FakePicamera:

        def capture_array(self):
            return pixels

    clock = Mock()
    clock.now.return_value.to_msg.return_value = timestamp
    node = SimpleNamespace(_camera=FakePicamera(), get_clock=lambda: clock)
    module = 'flexible_drones_camera.pi_camera_node'
    with patch(f'{module}._PICAMERA2_AVAILABLE', True), \
            patch(f'{module}.Picamera2', FakePicamera, create=True):
        frame, stamp = PiCameraNode._capture_frame(node)

    np.testing.assert_array_equal(frame, pixels)
    assert stamp == timestamp


def test_camera_info_matches_actual_frame_resolution():
    saved = CameraInfo(width=1280, height=960)
    saved.k = [1000.0, 0.0, 640.0, 0.0, 1000.0, 480.0, 0.0, 0.0, 1.0]
    logger = Mock()
    node = SimpleNamespace(
        _camera_info=saved,
        _uncalibrated_camera_info=None,
        _camera_info_lock=Lock(),
        _publish_compressed=False,
        _encoding='bgr8',
        _frame_id='camera_optical_frame',
        _image_pub=Mock(),
        _info_pub=Mock(),
        get_logger=lambda: logger,
    )
    node._build_camera_info = lambda width, height: PiCameraNode._build_camera_info(
        node, width, height
    )

    assert PiCameraNode._publish_frame(node, np.zeros((480, 640, 3), np.uint8), Time(sec=1))
    info = node._info_pub.publish.call_args.args[0]
    assert (info.width, info.height) == (640, 480)
    assert list(info.k) == [0.0] * 9
    assert list(info.p) == [0.0] * 12
    assert info.header == node._image_pub.publish.call_args.args[0].header
    logger.warning.assert_called_once()

    assert PiCameraNode._publish_frame(node, np.zeros((960, 1280, 3), np.uint8), Time(sec=2))
    assert node._info_pub.publish.call_args.args[0] is saved


def test_compressed_format_validation():
    assert _compressed_format('jpg') == 'jpg'
    assert _compressed_format('.JPEG') == 'jpg'
    assert _compressed_format('PNG') == 'png'
    with pytest.raises(ValueError, match='compressed_format'):
        _compressed_format('jgp')


@pytest.mark.parametrize('failure', ['capture', 'encode', 'convert'])
def test_camera_worker_retries_after_frame_error(failure):
    node = Mock(_publish_period=1.0)
    node._stop_event.is_set.side_effect = [False, False, True]
    pixels = np.zeros((8, 8, 3), np.uint8)
    good = (pixels, Time(sec=2))
    if failure == 'capture':
        node._capture_frame.side_effect = [RuntimeError('capture failed'), good]
    else:
        node._capture_frame.side_effect = [(pixels, Time(sec=1)), good]
        error = cv2.error('encoding failed') if failure == 'encode' else ValueError('bad frame')
        node._publish_frame.side_effect = [error, True]

    PiCameraNode._run_loop(node)

    node.get_logger.return_value.error.assert_called_once()
    node._publish_frame.assert_called_with(*good)
    assert node._stop_event.wait.call_count == 2
