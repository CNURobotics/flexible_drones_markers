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

"""Record camera, marker, and TF messages for a drone run."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _record(context):
    """Resolve the drone namespace and start rosbag2 recording."""
    drone = LaunchConfiguration('drone').perform(context).strip('/')
    prefix = f'/{drone}' if drone else ''
    topics = [
        f'{prefix}/image_raw',
        f'{prefix}/image_raw/compressed',
        f'{prefix}/camera_info',
        f'{prefix}/marker/id',
        f'{prefix}/marker/pose',
        '/tf', '/tf_static', '/clock',
    ]
    topics.extend(LaunchConfiguration('extra_topics').perform(context).split())
    qos_path = Path(get_package_share_directory('flexible_drones_markers')) / (
        'config/record_markers_qos.yaml'
    )
    command = [
        'ros2', 'bag', 'record',
        '--storage', LaunchConfiguration('storage').perform(context),
        '--qos-profile-overrides-path', str(qos_path),
    ]
    output = LaunchConfiguration('output').perform(context)
    if output:
        output = Path(output).expanduser()
    else:
        root = Path.home() / '.ros'
        root.mkdir(parents=True, exist_ok=True)
        name = drone.replace('/', '_') or 'root'
        run = 1
        output = root / f'{name}_run_{run}'
        while output.exists():
            run += 1
            output = root / f'{name}_run_{run}'
    command.extend(['--output', str(output)])
    if LaunchConfiguration('use_sim_time').perform(context).lower() == 'true':
        command.append('--use-sim-time')
    command.extend(['--topics', *dict.fromkeys(topics)])
    return [ExecuteProcess(cmd=command, output='screen')]


def generate_launch_description():
    """Expose recording options without starting camera or detector nodes."""
    return LaunchDescription([
        DeclareLaunchArgument('drone', default_value='px5',
                              description='Namespace for camera and marker topics.'),
        DeclareLaunchArgument('output', default_value='',
                              description='New bag directory; empty uses ~/.ros/<drone>_run_<number>.'),
        DeclareLaunchArgument('storage', default_value='mcap', choices=['mcap', 'sqlite3'],
                              description='Bag storage format.'),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false'],
                              description='Timestamp recordings with /clock; waits for clock messages.'),
        DeclareLaunchArgument('extra_topics', default_value='',
                              description='Space-separated additional absolute topics to record.'),
        OpaqueFunction(function=_record),
    ])
