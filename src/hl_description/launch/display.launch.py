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
Show the G1 description in RViz with joint sliders (no simulation).

    ros2 launch hl_description display.launch.py [variant:=pinned|floating] [gui:=true]
"""

import pathlib

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import yaml


def generate_launch_description():
    share = FindPackageShare('hl_description')
    description = ParameterValue(
        Command([
            FindExecutable(name='xacro'), ' ',
            PathJoinSubstitution([share, 'urdf', 'g1.urdf.xacro']),
            ' variant:=', LaunchConfiguration('variant'),
            ' armature:=', LaunchConfiguration('armature'),
            ' sim:=false']),
        value_type=str)
    postures = yaml.safe_load(
        (pathlib.Path(get_package_share_directory('hl_description')) / 'config' /
         'postures.yaml').read_text())
    # joint_state_publisher starts the sliders at the 'stand' posture.
    initial = {'zeros': postures['postures']['stand']}

    return LaunchDescription([
        DeclareLaunchArgument('variant', default_value='pinned', choices=['pinned', 'floating']),
        DeclareLaunchArgument('armature', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument(
            'gui', default_value='true', choices=['true', 'false'],
            description='Joint sliders (joint_state_publisher_gui)'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{'robot_description': description}]),
        Node(
            package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
            parameters=[initial], condition=IfCondition(LaunchConfiguration('gui'))),
        Node(
            package='joint_state_publisher', executable='joint_state_publisher',
            parameters=[initial], condition=UnlessCondition(LaunchConfiguration('gui'))),
        Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', PathJoinSubstitution([share, 'rviz', 'display.rviz'])],
            condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
