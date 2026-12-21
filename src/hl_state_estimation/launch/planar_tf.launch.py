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
TF of locomotion mode L1 'planar': map -> odom -> base_footprint -> pelvis.

The planar odometry node publishes odom -> base_footprint and /odom from the virtual joints.
map -> odom stays the identity until a localizer owns it (WP2.3), because the odometry of the
virtual joints does not drift.
"""

import pathlib

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def static_transform(parent, child, z='0'):
    # Static transforms do not need the simulation clock: no /clock subscription.
    return Node(
        package='tf2_ros', executable='static_transform_publisher',
        name=f'tf_{parent}_to_{child}',
        arguments=['--z', z, '--frame-id', parent, '--child-frame-id', child])


def generate_launch_description():
    postures = pathlib.Path(get_package_share_directory('hl_description')) / 'config' / \
        'postures.yaml'
    height = float(yaml.safe_load(postures.read_text())['pinned']['pelvis_height'])
    return LaunchDescription([
        DeclareLaunchArgument('pelvis_height', default_value=repr(height),
                              description='Height of the pelvis above the floor [m]'),
        static_transform('map', 'odom'),
        static_transform('base_footprint', 'pelvis', z=LaunchConfiguration('pelvis_height')),
        # The stamps come from the joint states, so this node needs no /clock subscription.
        Node(package='hl_state_estimation', executable='planar_odometry.py', output='screen'),
    ])
