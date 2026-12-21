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
"""
TF of locomotion mode L0 'pinned': map -> odom -> base_footprint -> pelvis, all static.

hl_state_estimation owns these transforms in every mode (architecture §7.2). In L0 the pelvis is
welded to the world, so map and odom coincide with the world origin and the pelvis stands at
the pinned height of hl_description/config/postures.yaml.
"""

import pathlib

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def static_transform(parent, child, x='0', y='0', z='0', yaw='0'):
    # Static transforms do not need the simulation clock: no /clock subscription.
    return Node(
        package='tf2_ros', executable='static_transform_publisher',
        name=f'tf_{parent}_to_{child}',
        arguments=['--x', x, '--y', y, '--z', z, '--yaw', yaw,
                   '--frame-id', parent, '--child-frame-id', child])


def generate_launch_description():
    postures = pathlib.Path(get_package_share_directory('hl_description')) / 'config' / \
        'postures.yaml'
    height = float(yaml.safe_load(postures.read_text())['pinned']['pelvis_height'])
    return LaunchDescription([
        DeclareLaunchArgument('pelvis_height', default_value=repr(height),
                              description='Height of the welded pelvis [m]'),
        *[DeclareLaunchArgument(f'base_{axis}', default_value='0',
                                description=f'Where the welded robot stands: {axis} [m, rad]')
          for axis in ('x', 'y', 'yaw')],
        static_transform('map', 'odom'),
        static_transform('odom', 'base_footprint', x=LaunchConfiguration('base_x'),
                         y=LaunchConfiguration('base_y'), yaw=LaunchConfiguration('base_yaw')),
        static_transform('base_footprint', 'pelvis', z=LaunchConfiguration('pelvis_height')),
    ])
