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

"""Launch camera node and marker detector node together."""

from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription(
        [
            # Detector parameters
            DeclareLaunchArgument(
                'id_topic',
                default_value='marker/id',
                description='Topic for detected marker ID string.',
            ),
            DeclareLaunchArgument(
                'pose_topic',
                default_value='marker/pose',
                description='Topic for detected marker PoseStamped in target_frame.',
            ),
            DeclareLaunchArgument(
                'target_frame',
                default_value='map',
                description='TF frame to express detected marker pose in.',
            ),
            DeclareLaunchArgument(
                'tf_timeout',
                default_value='0.1',
                description='Seconds to wait for a TF transform.',
            ),
            DeclareLaunchArgument(
                'detector_type',
                default_value='aruco',
                description=(
                    'Detector backend: "aruco", "apriltag" or a fully-qualified class path '
                    'e.g. my_pkg.my_module.MyDetector.'
                ),
            ),
            DeclareLaunchArgument(
                'calibration_source',
                default_value='auto',
                description=(
                    'Calibration source: auto, camera_info, or parameters.'
                ),
            ),
            DeclareLaunchArgument(
                'family',
                default_value='tag36h11',
                description='AprilTag family recognized by dt-apriltags.',
            ),
            DeclareLaunchArgument(
                'tag_size',
                default_value='0.25',
                description='AprilTag encoded side length in metres, excluding white backing.',
            ),
            DeclareLaunchArgument(
                'marker_length',
                default_value='0.186',
                description='Physical side length of the ArUco marker in metres.',
            ),
            DeclareLaunchArgument(
                'dictionary',
                default_value='DICT_4X4_50',
                description='ArUco dictionary name.',
            ),
            DeclareLaunchArgument(
                'publish_unknown_id',
                default_value='true',
                description='Publish "unknown" on id_topic when no marker is detected.',
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare('flexible_drones_camera'),
                        'launch',
                        'bringup_camera.launch.py',
                    ])
                )
            ),
            Node(
                package='flexible_drones_markers',
                executable='marker_detector_node',
                name='marker_detector_node',
                namespace=LaunchConfiguration('camera_namespace'),
                parameters=[
                    {
                        'image_topic': LaunchConfiguration('image_topic'),
                        'camera_info_topic': LaunchConfiguration('camera_info_topic'),
                        'id_topic': LaunchConfiguration('id_topic'),
                        'pose_topic': LaunchConfiguration('pose_topic'),
                        'target_frame': LaunchConfiguration('target_frame'),
                        'tf_timeout': LaunchConfiguration('tf_timeout'),
                        'detector_type': LaunchConfiguration('detector_type'),
                        'calibration_source': LaunchConfiguration('calibration_source'),
                        'family': LaunchConfiguration('family'),
                        'tag_size': LaunchConfiguration('tag_size'),
                        'marker_length': LaunchConfiguration('marker_length'),
                        'dictionary': LaunchConfiguration('dictionary'),
                        'publish_unknown_id': LaunchConfiguration('publish_unknown_id'),
                        'publish_compressed': LaunchConfiguration('publish_compressed'),
                    }
                ],
                output='screen',
            ),
        ]
    )
