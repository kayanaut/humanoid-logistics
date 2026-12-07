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
Launch the Foxglove bridge for live viewing.

Connect the Foxglove app to ws://127.0.0.1:8765 and import layouts/engineering_v0.json.

    ros2 launch hl_monitoring foxglove.launch.py [port:=8765] [address:=127.0.0.1]

The bridge listens on localhost only by default; address:=0.0.0.0 exposes it to the network.
Remote access through Foxglove's cloud stays off.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# The bridge's default allowlist matches lower-case extensions only; the Unitree meshes are .STL.
ASSET_URI_ALLOWLIST = [
    r'^package://(?:[-\w%]+/)*[-\w%.]+\.'
    r'(?:dae|fbx|glb|gltf|jpeg|jpg|mtl|obj|png|stl|STL|tif|tiff|urdf|webp|xacro)$',
]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='8765'),
        DeclareLaunchArgument(
            'address', default_value='127.0.0.1',
            description='Interface to listen on (0.0.0.0: all interfaces)'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
            output='screen',
            parameters=[{
                'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
                'address': LaunchConfiguration('address'),
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
                'asset_uri_allowlist': ASSET_URI_ALLOWLIST,
                'remote_access': False,
                'include_hidden': False,
                'max_qos_depth': 10,
                'send_buffer_limit': 50000000,
            }]),
    ])
