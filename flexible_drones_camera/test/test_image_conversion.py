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

"""Verify image transport preserves BGR colors without cv_bridge."""

import struct
from types import SimpleNamespace
from unittest.mock import Mock, patch

import cv2
import numpy as np
import pytest
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Header

from flexible_drones_camera.pi_camera_node import PiCameraNode
from flexible_drones_camera.image_conversion import (
    bgr8_to_image, image_to_bgr8, require_bgr8,
)


def test_raw_round_trip():
    """Preserve noncontiguous pixels, metadata, and channel order."""
    frame = np.arange(72, dtype=np.uint8).reshape(4, 6, 3)[:, ::2]
    header = Header(frame_id='camera')
    message = bgr8_to_image(frame, header=header)
    assert message.header == header
    assert message.encoding == 'bgr8'
    assert message.step == 9
    assert message.is_bigendian == 0
    np.testing.assert_array_equal(image_to_bgr8(message), frame)


def test_raw_output_fills_existing_buffer(monkeypatch):
    """Avoid per-byte field validation by filling the ROS buffer in place."""
    monkeypatch.setenv('ROS_PYTHON_CHECK_FIELDS', '1')
    message = Image()
    buffer = message.data
    frame = np.arange(18, dtype=np.uint8).reshape(2, 3, 3)
    with patch('flexible_drones_camera.image_conversion.Image', return_value=message):
        result = bgr8_to_image(frame)
    assert result.data is buffer
    assert bytes(buffer) == frame.tobytes()


@pytest.mark.parametrize('encoding', ['bgr8', 'rgb8', 'mono8'])
def test_padded_raw_input(encoding):
    """Ignore row padding and normalize supported inputs to BGR."""
    channels = 1 if encoding == 'mono8' else 3
    pixels = np.arange(2 * 3 * channels, dtype=np.uint8).reshape(2, -1)
    padded = np.pad(pixels, ((0, 0), (0, 5)), constant_values=255)
    message = Image(height=2, width=3, encoding=encoding,
                    step=padded.shape[1], data=padded.tobytes())
    expected = pixels.reshape(2, 3, channels)
    if encoding == 'rgb8':
        expected = expected[:, :, ::-1]
    elif encoding == 'mono8':
        expected = np.repeat(expected, 3, axis=2)
    np.testing.assert_array_equal(image_to_bgr8(message), expected)


def test_jpeg_preserves_sensor_orientation():
    """Keep calibrated pixel coordinates even when EXIF requests rotation."""
    frame = np.zeros((12, 24, 3), dtype=np.uint8)
    frame[:, :12] = 255
    success, encoded = cv2.imencode('.jpg', frame)
    assert success
    # Insert an EXIF APP1 segment with one TIFF entry, orientation 6 (90° CW).
    exif = b'Exif\x00\x00II' + struct.pack('<HIHHHIII', 42, 8, 1, 0x0112, 3, 1, 6, 0)
    segment = b'\xff\xe1' + struct.pack('>H', len(exif) + 2) + exif
    jpeg = encoded.tobytes()
    message = CompressedImage(format='jpeg', data=jpeg[:2] + segment + jpeg[2:])
    np.testing.assert_array_equal(image_to_bgr8(message), cv2.imdecode(encoded, cv2.IMREAD_COLOR))


@pytest.mark.parametrize('extension', ['.png', '.jpg'])
def test_compressed_colors(extension):
    """Decode red and blue without swapping channels."""
    frame = np.zeros((32, 32, 3), dtype=np.uint8)
    frame[:, :16] = [255, 0, 0]
    frame[:, 16:] = [0, 0, 255]
    success, encoded = cv2.imencode(extension, frame)
    assert success
    message = CompressedImage(format='bgr8; jpeg compressed bgr8',
                              data=encoded.tobytes())
    decoded = image_to_bgr8(message)
    np.testing.assert_allclose(decoded[:, 4], frame[:, 4], atol=2)
    np.testing.assert_allclose(decoded[:, 27], frame[:, 27], atol=2)


@pytest.mark.parametrize('message', [
    CompressedImage(data=b''),
    CompressedImage(data=b'invalid'),
    CompressedImage(format='16UC1; compressedDepth png', data=b'invalid'),
    Image(height=1, width=1, encoding='16UC1', step=2, data=b'00'),
    Image(height=1, width=1, encoding='bgr8', step=2, data=b'00'),
    Image(height=2, width=1, encoding='bgr8', step=3, data=b'000'),
    Image(height=0, width=1, encoding='bgr8', step=3),
])
def test_invalid_messages(message):
    """Reject invalid input before it reaches a detector."""
    with pytest.raises(ValueError):
        image_to_bgr8(message)


@pytest.mark.parametrize('frame', [
    np.zeros((2, 2, 3), dtype=np.float32),
    np.zeros((2, 2), dtype=np.uint8),
    np.zeros((0, 2, 3), dtype=np.uint8),
])
def test_invalid_output(frame):
    """Reject arrays that cannot truthfully be labeled BGR8."""
    with pytest.raises(ValueError):
        bgr8_to_image(frame)


def test_output_encoding():
    """Reject unsupported output encodings rather than mislabel pixels."""
    require_bgr8('bgr8')
    with pytest.raises(ValueError):
        require_bgr8('rgb8')


def test_picamera_capture_preserves_bgr():
    """Pass Picamera2 RGB888 bytes through without a red/blue swap."""
    frame = np.array([[[255, 0, 0], [0, 0, 255]]], dtype=np.uint8)
    module = 'flexible_drones_camera.pi_camera_node'
    with patch(f'{module}._PICAMERA2_AVAILABLE', True), \
            patch(f'{module}.Picamera2', Mock, create=True):
        camera = Mock()
        camera.capture_array.return_value = frame
        clock = Mock()
        node = SimpleNamespace(_camera=camera, get_clock=lambda: clock)
        captured, stamp = PiCameraNode._capture_frame(node)
        assert captured is frame
        assert stamp == clock.now().to_msg()


def test_camera_jpeg_republisher_round_trip():
    """Exercise camera encoding and republisher decoding with ROS messages."""
    from flexible_drones_camera.compressed_image_republisher_node import (
        CompressedImageRepublisherNode,
    )
    frame = np.full((16, 16, 3), [240, 40, 10], dtype=np.uint8)
    camera = SimpleNamespace(_compressed_format='jpg', _jpeg_quality=95,
                             _encoding='bgr8')
    compressed = PiCameraNode._encode_compressed_image(camera, frame)
    compressed.header.frame_id = 'optical'
    assert compressed.format == 'bgr8; jpeg compressed bgr8'
    publisher = Mock()
    republisher = SimpleNamespace(_rectifier=None, _raw_pub=publisher, _update_delay_stats=Mock())
    assert CompressedImageRepublisherNode._publish_compressed_msg(republisher, compressed)
    raw = publisher.publish.call_args.args[0]
    assert raw.header == compressed.header
    assert raw.encoding == 'bgr8'
    np.testing.assert_allclose(image_to_bgr8(raw), frame, atol=2)
