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

"""Convert ROS images to and from BGR8 using NumPy and OpenCV."""

import cv2
import numpy as np
from sensor_msgs.msg import CompressedImage, Image


def require_bgr8(encoding: str) -> None:
    """Reject output encodings that would mislabel BGR camera pixels."""
    if encoding != 'bgr8':
        raise ValueError(f'Only bgr8 output is supported, got {encoding!r}')


def image_to_bgr8(message: Image | CompressedImage) -> np.ndarray:
    """Decode JPEG/PNG or raw bgr8, rgb8, and mono8 images into BGR8."""
    if isinstance(message, CompressedImage):
        if 'compressedDepth' in message.format:
            raise ValueError('Compressed depth images are not supported')
        data = np.frombuffer(message.data, dtype=np.uint8)
        if data.size == 0:
            raise ValueError('Empty compressed image')
        # CameraInfo describes the stored pixels before any EXIF rotation.
        frame = cv2.imdecode(data, cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
        if frame is None:
            raise ValueError('Invalid compressed image')
        return frame

    channels = {'bgr8': 3, 'rgb8': 3, 'mono8': 1}.get(message.encoding)
    if channels is None:
        raise ValueError(f'Unsupported raw image encoding: {message.encoding!r}')
    height, width, step = message.height, message.width, message.step
    if height <= 0 or width <= 0 or step < width * channels:
        raise ValueError('Invalid raw image dimensions or row stride')
    data = np.frombuffer(message.data, dtype=np.uint8)
    if data.size != height * step:
        raise ValueError('Raw image data length does not match height * step')
    # Respect padding at the end of each row. Eight-bit samples have no endianness.
    frame = data.reshape(height, step)[:, :width * channels]
    if channels == 1:
        return cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    frame = frame.reshape(height, width, channels)
    if message.encoding == 'rgb8':
        return cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    return np.ascontiguousarray(frame)


def bgr8_to_image(frame: np.ndarray, *, header=None) -> Image:
    """Serialize a uint8 BGR array as a tightly packed ROS Image."""
    if frame.dtype != np.uint8 or frame.ndim != 3 or frame.shape[2] != 3:
        raise ValueError('Expected a uint8 array with shape (height, width, 3)')
    if frame.shape[0] == 0 or frame.shape[1] == 0:
        raise ValueError('Cannot publish an empty image')
    message = Image()
    if header is not None:
        message.header = header
    message.height, message.width = frame.shape[:2]
    message.encoding = 'bgr8'
    message.is_bigendian = 0
    message.step = message.width * 3
    # The ROS field setter can validate each byte individually.
    message.data.frombytes(frame.tobytes())
    return message
