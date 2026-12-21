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

"""One-command P1 stack for seeded picks, perception and mission execution."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    arguments = {
        'scenario': 'p1_cell',
        'locomotion_mode': 'pinned',
        'mission': 'stationary_mission',
        'navigation': 'false',
        'obstacles': '0',
        'lighting': 'fixed',
        'fault': '',
        'lift_m': '0.10',
        'seed': '0',
        'headless': 'false',
        'camera': 'true',
        'lidar': 'true',
        'camera_rate': '15',
        'lidar_rate': '10',
        'grasp_assist': 'true',
        'grasp_mode': 'assisted',
        'arm_gains': 'p1',
        'manipulation_params': '',
        'base_pose': '',
        'ik_seed': '42',
        'ik_seed_pick_lift': '-1',
        'ik_seed_place_carry': '-1',
        'object_source': 'fiducial',
        'foxglove': 'true',
        'groot2': 'true',
        'record': 'false',
        'record_profile': 'p1',
        'record_label': 'p1',
        'record_output': 'data/bags',
        'kpi_output': 'data/kpi/p1',
    }
    declarations = [DeclareLaunchArgument(name, default_value=value)
                    for name, value in arguments.items()]
    launch_path = (get_package_share_directory('hl_bringup') + '/launch/sim.launch.py')
    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_path),
        launch_arguments={
            **{name: LaunchConfiguration(name) for name in arguments},
            'mission_stack': 'true',
        }.items())
    return LaunchDescription([*declarations, include])
