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

import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
import yaml


def generate_launch_description():
    config_dir = Path(get_package_share_directory('hl_moveit_config')) / 'config'
    description = Path(get_package_share_directory('hl_description')) / 'urdf' / 'g1.urdf.xacro'
    config = (MoveItConfigsBuilder('g1', package_name='hl_moveit_config')
              .robot_description(file_path=str(description),
                                 mappings={'variant': 'pinned', 'sim': 'false'})
              .robot_description_semantic(file_path=str(config_dir / 'g1.srdf'))
              .robot_description_kinematics(file_path=str(config_dir / 'kinematics.yaml'))
              .trajectory_execution(file_path=str(config_dir / 'moveit_controllers.yaml'))
              .planning_pipelines(
                  default_planning_pipeline='ompl',
                  pipelines=['ompl', 'pilz_industrial_motion_planner'])
              .to_moveit_configs())
    pilz = yaml.safe_load((config_dir / 'pilz_cartesian_limits.yaml').read_text())
    keep_plugins_loaded = str(Path(get_package_prefix('hl_moveit_config')) / 'lib' /
                              'libhl_move_group_keep_plugins_loaded.so')
    preload = os.environ.get('LD_PRELOAD', '')
    if keep_plugins_loaded not in preload.split(':'):
        preload = ':'.join(value for value in (keep_plugins_loaded, preload) if value)
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=[config.to_dict(), pilz, {'use_sim_time': use_sim_time}],
             additional_env={'LD_PRELOAD': preload}),
    ])
