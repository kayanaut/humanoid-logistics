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
Nav2 on the planar base: floor map, planner, MPPI controller and collision monitor.

    ros2 launch hl_navigation navigation.launch.py map:=<map.yaml> [localization:=none|amcl]

Nav2 serves /navigate_to_pose. The collision monitor takes the velocities of the controller, slows
the robot down in front of an obstacle and publishes /cmd_vel_nav for the velocity gate. With
localization:=amcl, AMCL matches the planar LiDAR scan against the map and publishes map -> odom;
hl_state_estimation then leaves that transform out.

All servers share one process, which loads them itself (src/nav2_servers.cpp). As separate
processes they sometimes never started, because an answer between two processes got lost. There is
no behavior_server: this robot is wide and may carry a box, so it must not spin or reverse on its
own (see config/navigate.xml).
"""

import pathlib

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

KEEP_LOADED = ('liblayers.so', 'libmppi_controller.so', 'libnav2_lifecycle_manager_core.so')


def generate_launch_description():
    config = pathlib.Path(get_package_share_directory('hl_navigation')) / 'config'
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map.yaml of the hall'),
        DeclareLaunchArgument('params', default_value=str(config / 'nav2.yaml'),
                              description='Nav2 parameter file'),
        DeclareLaunchArgument('localization', default_value='none', choices=['none', 'amcl'],
                              description='amcl: localize on the map and own map -> odom'),
        DeclareLaunchArgument('cmd_vel_shaping', default_value='false',
                              choices=['true', 'false'],
                              description='Raise sub-dead-zone P3 correction commands before '
                                          'the collision monitor'),
        DeclareLaunchArgument('arms', default_value='home', choices=['home', 'holding'],
                              description='What the arms do at the start, for the LiDAR filter '
                                          'and the footprint; hl_manipulation reports changes'),
        DeclareLaunchArgument('walking', default_value='false', choices=['true', 'false'],
                              description='Legs carry the robot, which holds a box closer'),
        DeclareLaunchArgument('minimum_linear_x', default_value='0.2'),
        DeclareLaunchArgument('minimum_linear_y', default_value='0.2',
                              description='Sideways speed for a lone correction'),
        DeclareLaunchArgument('minimum_angular_z', default_value='0.2'),
        DeclareLaunchArgument('input_deadband', default_value='0.05',
                              description='Ignore tiny Nav2 signals below this magnitude'),
        DeclareLaunchArgument('lateral_deadband', default_value='0.02',
                              description='The same for a lone sideways command'),
        Node(
            package='hl_navigation', executable='cmd_vel_shaper.py', output='screen',
            condition=IfCondition(LaunchConfiguration('cmd_vel_shaping')),
            parameters=[{
                'minimum_linear_x': LaunchConfiguration('minimum_linear_x'),
                'minimum_linear_y': LaunchConfiguration('minimum_linear_y'),
                'minimum_angular_z': LaunchConfiguration('minimum_angular_z'),
                'input_deadband': LaunchConfiguration('input_deadband'),
                'lateral_deadband': LaunchConfiguration('lateral_deadband'),
            }]),
        Node(package='hl_navigation', executable='lidar_filter.py', output='screen',
             parameters=[{'arms': LaunchConfiguration('arms'),
                          'walking': LaunchConfiguration('walking'),
                          'scan_enabled': PythonExpression(
                 ["'", LaunchConfiguration('localization'), "' == 'amcl'"])}]),
        # Without a name here: it would rename every server in the process.
        Node(
            package='hl_navigation', executable='nav2_servers', output='screen',
            arguments=['--localization', LaunchConfiguration('localization')],
            parameters=[LaunchConfiguration('params'), {
                'yaml_filename': LaunchConfiguration('map'),
                'default_nav_to_pose_bt_xml': str(config / 'navigate.xml')}],
            # Nav2 unloads its libraries before it destroys objects whose code they hold, which
            # crashes the process when it stops. A preloaded library stays in memory.
            additional_env={'LD_PRELOAD': ':'.join(KEEP_LOADED)}),
    ])
