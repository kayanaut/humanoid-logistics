# Copyright 2026 The humanoid-logistics authors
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

"""Start MoveIt with the saved robot model and fixed pelvis TF, without Gazebo."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro
import yaml


def generate_launch_description():
    model = str(Path(get_package_share_directory('hl_description')) / 'urdf' / 'g1.urdf.xacro')
    description = xacro.process_file(
        model, mappings={'variant': 'pinned', 'sim': 'false'}).toxml()
    move_group = str(Path(get_package_share_directory('hl_moveit_config')) / 'launch' /
                     'move_group.launch.py')
    posture_file = Path(get_package_share_directory('hl_description')) / 'config' / 'postures.yaml'
    height = float(yaml.safe_load(posture_file.read_text())['pinned']['pelvis_height'])
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='replay_robot_state_publisher', output='screen',
             parameters=[{'robot_description': description, 'use_sim_time': False}]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='replay_pelvis_tf', output='screen',
             arguments=['0', '0', str(height), '0', '0', '0', 'map', 'pelvis']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(move_group),
            launch_arguments={'use_sim_time': 'false'}.items()),
    ])
