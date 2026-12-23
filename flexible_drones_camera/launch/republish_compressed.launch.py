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

"""Launch compressed-to-raw camera image republisher."""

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
                'compressed_topic',
                default_value='camera/image_raw/compressed',
                description='Compressed image topic to subscribe to.',
            ),
            DeclareLaunchArgument(
                'raw_topic',
                default_value='camera/image_raw',
                description='Raw image topic to publish.',
            ),
            DeclareLaunchArgument(
                'rectify', default_value='false', choices=['true', 'false'],
                description='Also publish CPU-rectified images with their own CameraInfo.',
            ),
            DeclareLaunchArgument(
                'camera_info_topic', default_value='',
                description='Original CameraInfo topic. Empty uses the compressed image base topic namespace.',
            ),
            DeclareLaunchArgument(
                'rectified_image_topic', default_value='',
                description='Rectified image topic. Empty uses rectified/image_rect beside the raw image topic.',
            ),
            DeclareLaunchArgument(
                'rectified_camera_info_topic', default_value='',
                description='Rectified CameraInfo topic. Empty uses camera_info beside the rectified image.',
            ),
            DeclareLaunchArgument(
                'camera_info_timeout', default_value='0.03',
                description='Maximum seconds to wait for matching CameraInfo after publishing the decoded frame.',
            ),
            DeclareLaunchArgument(
                'encoding',
                default_value='bgr8',
                description='Output encoding (only bgr8 is supported).',
            ),
            DeclareLaunchArgument(
                'input_reliability',
                default_value='best_effort',
                description='Compressed input QoS reliability: reliable or best_effort.',
            ),
            DeclareLaunchArgument(
                'output_reliability',
                default_value='best_effort',
                description='Raw output QoS reliability: reliable or best_effort.',
            ),
            DeclareLaunchArgument(
                'qos_depth',
                default_value='1',
                description='Input and output QoS queue depth.',
            ),
            DeclareLaunchArgument(
                'delay_ema_alpha',
                default_value='0.1',
                description='EMA alpha for republished image delay statistics.',
            ),
            DeclareLaunchArgument(
                'stats_log_period',
                default_value='10.0',
                description='Seconds between republisher statistics log lines.',
            ),
            Node(
                package='flexible_drones_camera',
                executable='compressed_image_republisher_node',
                name='compressed_image_republisher_node',
                parameters=[
                    {
                        'compressed_topic': LaunchConfiguration('compressed_topic'),
                        'raw_topic': LaunchConfiguration('raw_topic'),
                        'rectify': ParameterValue(LaunchConfiguration('rectify'), value_type=bool),
                        'camera_info_topic': ParameterValue(LaunchConfiguration('camera_info_topic'), value_type=str),
                        'rectified_image_topic': ParameterValue(LaunchConfiguration('rectified_image_topic'), value_type=str),
                        'rectified_camera_info_topic': ParameterValue(
                            LaunchConfiguration('rectified_camera_info_topic'), value_type=str
                        ),
                        'camera_info_timeout': ParameterValue(LaunchConfiguration('camera_info_timeout'), value_type=float),
                        'encoding': LaunchConfiguration('encoding'),
                        'input_reliability': LaunchConfiguration('input_reliability'),
                        'output_reliability': LaunchConfiguration('output_reliability'),
                        'qos_depth': LaunchConfiguration('qos_depth'),
                        'delay_ema_alpha': LaunchConfiguration('delay_ema_alpha'),
                        'stats_log_period': LaunchConfiguration('stats_log_period'),
                    }
                ],
                output='screen',
            ),
        ]
    )
