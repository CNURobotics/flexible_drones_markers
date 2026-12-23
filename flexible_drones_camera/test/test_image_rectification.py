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

"""Regression tests for optional rectification and CameraInfo pairing."""

from unittest.mock import Mock, patch

from builtin_interfaces.msg import Time
import cv2
import numpy as np
import pytest
from rclpy.context import Context
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, CompressedImage
from std_msgs.msg import Header

from flexible_drones_camera.compressed_image_republisher_node import CompressedImageRepublisherNode
from flexible_drones_camera.image_conversion import image_to_bgr8
from flexible_drones_camera.monocular_rectifier import MonocularRectifier


def _calibration(stamp=1, frame_id='optical_frame'):
    return CameraInfo(
        header=Header(stamp=Time(sec=stamp), frame_id=frame_id),
        width=32,
        height=24,
        distortion_model='plumb_bob',
        k=[20.0, 0.0, 16.0, 0.0, 20.0, 12.0, 0.0, 0.0, 1.0],
        r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        p=[20.0, 0.0, 18.0, 0.0, 0.0, 20.0, 12.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        d=[0.0] * 5,
    )


@pytest.fixture
def rectifying_node():
    context = Context()
    context.init(args=['--ros-args', '--disable-external-lib-logs'])
    try:
        node = CompressedImageRepublisherNode(
            context=context,
            parameter_overrides=[
                Parameter('rectify', value=True), Parameter('camera_info_timeout', value=0.0)
            ],
        )
        try:
            node._raw_pub = Mock()
            node._rectified_pub = Mock()
            node._rectified_info_pub = Mock()
            yield node
        finally:
            node.destroy_node()
    finally:
        context.shutdown()


def test_republisher_rectifies_only_with_matching_calibration(rectifying_node):
    node = rectifying_node
    calibration = _calibration()
    frame = np.zeros((24, 32, 3), dtype=np.uint8)
    frame[12, 16] = [20, 80, 200]
    ok, data = cv2.imencode('.png', frame)
    assert ok
    compressed = CompressedImage(format='png', data=data.tobytes())
    compressed.header = calibration.header

    node._camera_info_callback(_calibration(stamp=2))
    node._camera_info_callback(_calibration(frame_id='other_optical_frame'))
    assert node._publish_compressed_msg(compressed)
    node._rectified_pub.publish.assert_not_called()
    node._rectified_info_pub.publish.assert_not_called()

    # A matching timestamp and frame still requires usable intrinsics.
    node._camera_info_callback(CameraInfo(header=calibration.header, width=32, height=24))
    assert node._publish_compressed_msg(compressed)
    node._rectified_pub.publish.assert_not_called()
    node._rectified_info_pub.publish.assert_not_called()

    node._camera_info_callback(calibration)
    assert node._publish_compressed_msg(compressed)
    assert node._raw_pub.publish.call_count == 3
    raw = node._raw_pub.publish.call_args.args[0]
    np.testing.assert_array_equal(image_to_bgr8(raw), frame)

    rectified = node._rectified_pub.publish.call_args.args[0]
    rectified_info = node._rectified_info_pub.publish.call_args.args[0]
    assert rectified.header == rectified_info.header == raw.header == compressed.header
    assert (rectified_info.width, rectified_info.height) == (rectified.width, rectified.height)
    np.testing.assert_array_equal(image_to_bgr8(rectified)[12, 18], frame[12, 16])
    assert list(rectified_info.k) == [20.0, 0.0, 18.0, 0.0, 20.0, 12.0, 0.0, 0.0, 1.0]
    assert list(rectified_info.d) == [0.0] * 5
    np.testing.assert_array_equal(rectified_info.p, calibration.p)
    np.testing.assert_array_equal(rectified_info.r, calibration.r)
    assert calibration.k[2] == 16.0


def test_rectifier_reuses_maps_until_calibration_changes(monkeypatch):
    build_maps = Mock(wraps=cv2.initUndistortRectifyMap)
    monkeypatch.setattr(cv2, 'initUndistortRectifyMap', build_maps)
    rectifier = MonocularRectifier()
    frame = np.zeros((24, 32, 3), dtype=np.uint8)
    first = _calibration()
    second = _calibration(stamp=2)

    rectifier.rectify(frame, first)
    _, info = rectifier.rectify(frame, second)
    build_maps.assert_called_once()
    assert info.header == second.header

    second.d = [0.2, 0.0, 0.0, 0.0, 0.0]
    rectifier.rectify(frame, second)
    assert build_maps.call_count == 2


def _compressed_frame(stamp=1):
    ok, data = cv2.imencode('.png', np.zeros((24, 32, 3), dtype=np.uint8))
    assert ok
    return CompressedImage(header=_calibration(stamp).header, format='png', data=data.tobytes())


def test_republisher_recovers_after_conversion_error(rectifying_node):
    node = rectifying_node
    message = _compressed_frame()
    with patch(f'{node.__module__}.image_to_bgr8', side_effect=RuntimeError('decode error')):
        assert not node._publish_compressed_msg(message)
    node._raw_pub.publish.assert_not_called()
    assert node._publish_compressed_msg(message)
    node._raw_pub.publish.assert_called_once()


def test_rectification_recovers_after_type_error(rectifying_node):
    node = rectifying_node
    node._camera_info_callback(_calibration())
    with patch.object(node._rectifier, 'rectify', side_effect=TypeError('invalid calibration')):
        assert node._publish_compressed_msg(_compressed_frame())
    node._rectified_pub.publish.assert_not_called()
    node._rectified_info_pub.publish.assert_not_called()
    node._camera_info_callback(_calibration(2))
    assert node._publish_compressed_msg(_compressed_frame(2))
    assert node._raw_pub.publish.call_count == 2
    node._rectified_pub.publish.assert_called_once()


def test_negative_timestamp_skips_only_delay_sample(rectifying_node):
    node = rectifying_node
    node._camera_info_callback(_calibration(-1))
    assert node._publish_compressed_msg(_compressed_frame(-1))
    assert node._delay_ema is None
    node._rectified_pub.publish.assert_called_once()
    assert node._publish_compressed_msg(_compressed_frame())
    assert node._delay_ema is not None
    assert node._raw_pub.publish.call_count == 2
