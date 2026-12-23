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
Ground-truth or IMU plus leg-odometry TF for the floating P3 robot.

localization:=none publishes a fixed identity map -> odom. With localization:=amcl, AMCL in the
Nav2 process owns map -> odom, and this launch leaves it out.
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import LaunchConfigurationEquals
from launch_ros.actions import Node


def select_estimator(context):
    estimator = context.launch_configurations['state_estimator']
    pelvis_height = float(context.launch_configurations['pelvis_height'])
    if estimator == 'ground_truth':
        return [Node(package='hl_state_estimation', executable='p3_ground_truth.py',
                     output='screen')]
    if estimator != 'ekf':
        raise RuntimeError('state_estimator must be ground_truth or ekf')
    config = get_package_share_directory('hl_state_estimation') + '/config/p3_ekf.yaml'
    return [
        Node(
            package='hl_state_estimation', executable='p3_ground_truth.py', output='screen',
            parameters=[{'publish_tf': False,
                         'publish_pelvis_tf': False,
                         'output_topic': '/hl/p3/ground_truth/odom'}]),
        Node(package='hl_state_estimation', executable='p3_leg_odometry.py', output='screen'),
        Node(package='hl_state_estimation', executable='p3_pelvis_tf.py', output='screen',
             parameters=[{'pelvis_height': pelvis_height}]),
        Node(
            package='robot_localization', executable='ekf_node', name='ekf_filter_node',
            output='screen', parameters=[config],
            remappings=[('odometry/filtered', '/odom')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('state_estimator', default_value='ground_truth',
                              choices=['ground_truth', 'ekf']),
        DeclareLaunchArgument('pelvis_height', default_value='0.7892'),
        DeclareLaunchArgument('localization', default_value='none', choices=['none', 'amcl']),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='tf_map_to_odom', condition=LaunchConfigurationEquals('localization', 'none'),
            arguments=['--x', '0', '--y', '0', '--z', '0', '--yaw', '0',
                       '--frame-id', 'map', '--child-frame-id', 'odom']),
        OpaqueFunction(function=select_estimator),
    ])
