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

"""Check camera mounting rotations without opening camera hardware."""

import math
from types import SimpleNamespace
from unittest.mock import patch

from builtin_interfaces.msg import Time
import numpy as np
import pytest

from flexible_drones_camera.pi_camera_node import PiCameraNode


def rotation_matrix(transform):
    """Return the rotation matrix represented by a transform quaternion."""
    q = transform.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    assert x*x + y*y + z*z + w*w == pytest.approx(1.0)
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])


def test_mount_and_optical_axes():
    """Verify the requested mount and standard optical axes independently."""
    mount = PiCameraNode._make_static_transform(
        'px5', 'camera_link', (0, 0, -0.1), (0, math.pi / 2, 0),
    )
    assert mount.header.frame_id == 'px5'
    assert mount.child_frame_id == 'camera_link'
    assert mount.transform.translation.z == -0.1
    np.testing.assert_allclose(rotation_matrix(mount), [[0, 0, 1], [0, 1, 0], [-1, 0, 0]], atol=1e-12)
    optical = PiCameraNode._make_static_transform(
        'camera_link', 'camera_optical_frame', (0, 0, 0), (-math.pi/2, 0, -math.pi/2),
    )
    np.testing.assert_allclose(
        rotation_matrix(optical), [[0, 0, 1], [-1, 0, 0], [0, -1, 0]], atol=1e-12,
    )

    # Optical +Z (viewing direction) must point below the drone.
    composed = rotation_matrix(mount) @ rotation_matrix(optical)
    np.testing.assert_allclose(composed @ [0, 0, 1], [0, 0, -1], atol=1e-12)


@pytest.mark.parametrize('enabled', [True, False])
def test_static_tf_startup(enabled):
    """Send both frames together and honor the opt-out without camera access."""
    params = {
        'publish_static_tf': enabled, 'drone_frame_id': '', 'camera_link_frame': 'camera_link',
        'camera_x': 0.0, 'camera_y': 0.0, 'camera_z': -0.1,
        'camera_roll': 0.0, 'camera_pitch': math.pi / 2, 'camera_yaw': 0.0,
    }
    node = SimpleNamespace(
        get_parameter=lambda key: SimpleNamespace(value=params[key]),
        get_namespace=lambda: '/px5',
        _frame_id='camera_optical_frame',
        _make_static_transform=PiCameraNode._make_static_transform,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time())),
        get_logger=lambda: SimpleNamespace(info=lambda text: None),
    )
    with patch('flexible_drones_camera.pi_camera_node.StaticTransformBroadcaster') as broadcaster:
        PiCameraNode._publish_static_transforms(node)
        if enabled:
            transforms = broadcaster.return_value.sendTransform.call_args.args[0]
            assert [(t.header.frame_id, t.child_frame_id) for t in transforms] == [
                ('px5', 'camera_link'), ('camera_link', 'camera_optical_frame'),
            ]
        else:
            broadcaster.assert_not_called()
