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

"""Check detected marker TF parenting and timestamp preservation."""

from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import PoseStamped
import pytest

from flexible_drones_markers.detection.marker_detector_node import MarkerDetectorNode


def _pose(frame, x, z):
    pose = PoseStamped()
    pose.header.frame_id = frame
    pose.header.stamp.sec = 12
    pose.header.stamp.nanosec = 345
    pose.pose.position.x = x
    pose.pose.position.z = z
    pose.pose.orientation.w = 1.0
    return pose


@pytest.mark.parametrize('broadcast', [True, False])
def test_callback_broadcasts_transformed_detection(broadcast):
    camera_pose = _pose('camera_optical_frame', 0.2, 2.0)
    target_pose = _pose('map', 4.2, 0.005)
    node = SimpleNamespace(
        _detector=Mock(),
        _id_pub=Mock(),
        _pose_pub=Mock(),
        _transform_pose=Mock(return_value=target_pose),
        _broadcast_tf=broadcast,
        _broadcast_marker_tf=Mock(),
    )
    node._detector.detect.return_value = [('7', camera_pose)]
    MarkerDetectorNode._image_callback(node, Mock())
    node._transform_pose.assert_called_once_with(camera_pose)
    node._pose_pub.publish.assert_called_once_with(target_pose)
    if broadcast:
        node._broadcast_marker_tf.assert_called_once_with('7', target_pose)
    else:
        node._broadcast_marker_tf.assert_not_called()


def test_failed_world_transform_does_not_broadcast_camera_child():
    node = SimpleNamespace(
        _detector=Mock(),
        _id_pub=Mock(),
        _pose_pub=Mock(),
        _transform_pose=Mock(return_value=None),
        _broadcast_tf=True,
        _broadcast_marker_tf=Mock(),
    )
    node._detector.detect.return_value = [('7', _pose('camera_optical_frame', 0.2, 2.0))]
    MarkerDetectorNode._image_callback(node, Mock())
    node._pose_pub.publish.assert_not_called()
    node._broadcast_marker_tf.assert_not_called()


def test_marker_tf_preserves_world_pose_and_detection_time():
    node = SimpleNamespace(_tf_broadcaster=Mock(), _marker_frame_prefix='marker_')
    pose = _pose('map', 4.2, 0.005)
    MarkerDetectorNode._broadcast_marker_tf(node, '7', pose)
    transform = node._tf_broadcaster.sendTransform.call_args.args[0]
    assert transform.header == pose.header
    assert transform.child_frame_id == 'marker_7'
    assert transform.transform.translation.x == pose.pose.position.x
    assert transform.transform.translation.y == pose.pose.position.y
    assert transform.transform.translation.z == pose.pose.position.z
    assert transform.transform.rotation == pose.pose.orientation
