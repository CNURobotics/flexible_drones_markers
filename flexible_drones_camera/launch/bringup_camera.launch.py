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

"""Launch the Raspberry Pi camera node only."""

from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'camera_namespace',
                default_value='camera',
                description='Namespace prefix for all camera topics and services.',
            ),
            DeclareLaunchArgument(
                'image_topic',
                default_value='image_raw',
                description=(
                    'Base output image topic. /compressed is appended when '
                    'publish_compressed is true.'
                ),
            ),
            DeclareLaunchArgument(
                'publish_compressed',
                default_value='true',
                description='Publish sensor_msgs/CompressedImage instead of sensor_msgs/Image.',
            ),
            DeclareLaunchArgument(
                'compressed_format',
                default_value='jpg',
                description='Compressed image format, e.g. jpg or png.',
            ),
            DeclareLaunchArgument(
                'jpeg_quality',
                default_value='80',
                description='JPEG quality from 1 to 100 when compressed_format is jpg.',
            ),
            DeclareLaunchArgument(
                'image_reliability',
                default_value='best_effort',
                description='Image QoS reliability: reliable or best_effort.',
            ),
            DeclareLaunchArgument(
                'camera_info_topic',
                default_value='camera_info',
                description='Output topic for camera calibration info.',
            ),
            DeclareLaunchArgument(
                'camera_name',
                default_value='',
                description='YAML camera name; empty uses camera_namespace.',
            ),
            DeclareLaunchArgument(
                'camera_info_url',
                default_value='~/.ros/camera_info/camera.yaml',
                description='Calibration YAML path or file:// URL.',
            ),
            DeclareLaunchArgument(
                'publish_static_tf',
                default_value='true',
                description='Publish mounting and optical static TF transforms.',
            ),
            DeclareLaunchArgument(
                'drone_frame_id',
                default_value='',
                description='Parent TF frame; empty uses camera_namespace, or base_link without a namespace.',
            ),
            DeclareLaunchArgument(
                'camera_link_frame',
                default_value='camera_link',
                description='Camera mounting TF frame.',
            ),
            DeclareLaunchArgument(
                'camera_x',
                default_value='0.0',
                description='Camera mounting X in metres.',
            ),
            DeclareLaunchArgument(
                'camera_y',
                default_value='0.0',
                description='Camera mounting Y in metres.',
            ),
            DeclareLaunchArgument(
                'camera_z',
                default_value='-0.1',
                description='Camera mounting Z in metres.',
            ),
            DeclareLaunchArgument(
                'camera_roll',
                default_value='0.0',
                description='Camera mounting roll in radians.',
            ),
            DeclareLaunchArgument(
                'camera_pitch',
                default_value='1.5707963267948966',
                description='Camera mounting pitch in radians.',
            ),
            DeclareLaunchArgument(
                'camera_yaw',
                default_value='0.0',
                description='Camera mounting yaw in radians.',
            ),
            DeclareLaunchArgument(
                'frame_id',
                default_value='camera_optical_frame',
                description='TF frame id stamped on every image header.',
            ),
            DeclareLaunchArgument(
                'image_width',
                default_value='640',
                description='Capture width in pixels.',
            ),
            DeclareLaunchArgument(
                'image_height',
                default_value='480',
                description='Capture height in pixels.',
            ),
            DeclareLaunchArgument(
                'fps',
                default_value='30.0',
                description='Target capture and publish rate in Hz.',
            ),
            DeclareLaunchArgument(
                'gate_topic',
                default_value='sensor_gate',
                description=(
                    'std_msgs/Bool topic that opens (True) or closes (False) image publishing.'
                ),
            ),
            DeclareLaunchArgument(
                'gate_initially_open',
                default_value='true',
                description='Initial gate state at node startup.',
            ),
            DeclareLaunchArgument(
                'camera_index',
                default_value='0',
                description='Camera index for Picamera2 or the OpenCV VideoCapture fallback.',
            ),
            Node(
                package='flexible_drones_camera',
                executable='pi_camera_node',
                name='pi_camera_node',
                namespace=LaunchConfiguration('camera_namespace'),
                parameters=[
                    {
                        'image_topic': LaunchConfiguration('image_topic'),
                        'camera_info_topic': LaunchConfiguration('camera_info_topic'),
                        'camera_name': LaunchConfiguration('camera_name'),
                        'camera_info_url': LaunchConfiguration('camera_info_url'),
                        'publish_static_tf': ParameterValue(LaunchConfiguration('publish_static_tf'), value_type=bool),
                        'drone_frame_id': ParameterValue(LaunchConfiguration('drone_frame_id'), value_type=str),
                        'camera_link_frame': ParameterValue(LaunchConfiguration('camera_link_frame'), value_type=str),
                        'camera_x': ParameterValue(LaunchConfiguration('camera_x'), value_type=float),
                        'camera_y': ParameterValue(LaunchConfiguration('camera_y'), value_type=float),
                        'camera_z': ParameterValue(LaunchConfiguration('camera_z'), value_type=float),
                        'camera_roll': ParameterValue(LaunchConfiguration('camera_roll'), value_type=float),
                        'camera_pitch': ParameterValue(LaunchConfiguration('camera_pitch'), value_type=float),
                        'camera_yaw': ParameterValue(LaunchConfiguration('camera_yaw'), value_type=float),
                        'frame_id': LaunchConfiguration('frame_id'),
                        'image_width': LaunchConfiguration('image_width'),
                        'image_height': LaunchConfiguration('image_height'),
                        'fps': LaunchConfiguration('fps'),
                        'gate_topic': LaunchConfiguration('gate_topic'),
                        'gate_initially_open': LaunchConfiguration('gate_initially_open'),
                        'camera_index': LaunchConfiguration('camera_index'),
                        'publish_compressed': LaunchConfiguration('publish_compressed'),
                        'compressed_format': LaunchConfiguration('compressed_format'),
                        'jpeg_quality': LaunchConfiguration('jpeg_quality'),
                        'image_reliability': LaunchConfiguration('image_reliability'),
                    }
                ],
                output='screen',
            ),
        ]
    )
