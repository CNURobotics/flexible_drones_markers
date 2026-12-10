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

"""Generate and spawn configured fiducial markers into Gazebo Ionic."""

from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from flexible_drones_markers.simulation.marker_models import (
    load_marker_scene,
    render_marker_image,
    write_marker_sdf,
)


def _spawn_markers(context):
    """Generate marker assets and return one Gazebo spawner per marker."""
    config_file = LaunchConfiguration('config_file').perform(context)
    world = LaunchConfiguration('world').perform(context)
    publish_tf = LaunchConfiguration('publish_tf').perform(context).lower()
    publish_tf = publish_tf in ('true', '1', 'yes', 'on')
    parent_frame = LaunchConfiguration('parent_frame').perform(context)

    markers = load_marker_scene(config_file)
    temp_dir = Path(tempfile.mkdtemp(prefix='flexible_drones_markers_'))
    spawn_nodes = []
    tf_nodes = []
    for marker in markers:
        texture_path = render_marker_image(marker, temp_dir / f'{marker["name"]}.png')
        sdf_path = write_marker_sdf(
            marker, texture_path, temp_dir / f'{marker["name"]}.sdf'
        )
        x, y, z, roll, pitch, yaw = marker['pose']
        spawn_nodes.append(Node(
            package='ros_gz_sim',
            executable='create',
            name=f'{marker["name"]}_spawner',
            arguments=[
                '-world', world,
                '-file', str(sdf_path),
                '-name', marker['name'],
                '-allow_renaming', 'false',
                '-x', str(x), '-y', str(y), '-z', str(z),
                '-R', str(roll), '-P', str(pitch), '-Y', str(yaw),
            ],
            output='screen',
        ))
        if publish_tf:
            tf_nodes.append(Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name=f'{marker["name"]}_tf',
                arguments=[
                    '--x', str(x), '--y', str(y), '--z', str(z),
                    '--roll', str(roll), '--pitch', str(pitch), '--yaw', str(yaw),
                    '--frame-id', parent_frame,
                    '--child-frame-id', marker['name'],
                ],
                output='screen',
            ))

    actions = list(tf_nodes)
    for current_node, next_node in zip(spawn_nodes, spawn_nodes[1:]):
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=current_node,
            on_exit=[next_node],
        )))
    if spawn_nodes:
        actions.append(spawn_nodes[0])

    return actions


def generate_launch_description():
    """Build the marker scene launcher."""
    default_config = str(
        Path(get_package_share_directory('flexible_drones_markers'))
        / 'config'
        / 'gazebo_markers.yaml'
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=default_config,
            description='YAML marker scene to load.',
        ),
        DeclareLaunchArgument(
            'world',
            default_value='default',
            description='Name of the running Gazebo world.',
        ),
        DeclareLaunchArgument(
            'publish_tf',
            default_value='true',
            description='Publish static parent_frame-to-marker transforms.',
        ),
        DeclareLaunchArgument(
            'parent_frame',
            default_value='map',
            description='Parent frame for configured marker poses.',
        ),
        OpaqueFunction(function=_spawn_markers),
    ])
