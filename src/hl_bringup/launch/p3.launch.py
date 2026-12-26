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

"""Opt-in, sensorless floating-base P3 pilot; normal P1/P2 launch defaults stay unchanged."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


DEFAULTS = {
    'locomotion_mode': 'dynamic',
    'state_estimator': 'ekf',
    'scenario': '',
    'world': '',
    'headless': 'true',
    'camera': 'false',
    'lidar': 'false',
    'posture': 'p3_walk',
    'payload_mass': '0.0',
    'payload_hands': 'both',
    'record': 'true',
    'record_profile': 'p3',
    'record_label': 'p3_pilot',
    'foxglove': 'false',
    'grasp_assist': 'false',
    'mission_stack': 'false',
    'navigation': 'false',
    'navigation_shaping': 'true',
    'localization': 'none',
    'navigation_map': (get_package_share_directory('hl_navigation') +
                       '/maps/p3_hall.yaml'),
    'navigation_params': (get_package_share_directory('hl_navigation') +
                          '/config/nav2_p3.yaml'),
    'station_mission': 'false',
    'scenario_record': '',
}


def generate_launch_description():
    launch_path = get_package_share_directory('hl_bringup') + '/launch/sim.launch.py'
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in DEFAULTS.items()],
        DeclareLaunchArgument('record_output', default_value='data/bags'),
        DeclareLaunchArgument('seed', default_value='0'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_path),
            launch_arguments=[(name, LaunchConfiguration(name)) for name in DEFAULTS] + [
                ('record_output', LaunchConfiguration('record_output')),
                ('seed', LaunchConfiguration('seed')),
            ]),
    ])
