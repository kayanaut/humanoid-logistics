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
One-command P2 stack: carry a box from the table to the truck on the planar base.

This is the P1 stack with another scene, base and mission, plus Nav2. It takes every argument of
p1.launch.py, for example seed:=3 headless:=true, or obstacles:=2 for two obstacles in the way
that are not on the map.
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

ARGUMENTS = {
    'scenario': 'p2_warehouse',
    'locomotion_mode': 'planar',
    'mission': 'deliver_box',
    'navigation': 'true',
    'lighting': 'varied',
    'lift_m': '0.14',  # 4 cm above the highest truck deck (0.85 m) while the robot steps up
    'record_profile': 'p2',
    'record_label': 'p2',
    'kpi_output': 'data/kpi/p2',
}


def generate_launch_description():
    launch_path = get_package_share_directory('hl_bringup') + '/launch/p1.launch.py'
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in ARGUMENTS.items()],
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_path),
            launch_arguments=[(name, LaunchConfiguration(name)) for name in ARGUMENTS]),
    ])
