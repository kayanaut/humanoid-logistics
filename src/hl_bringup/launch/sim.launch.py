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
Simulation bring-up of the humanoid logistics cell.

    ros2 launch hl_bringup sim.launch.py [locomotion_mode:=pinned] [headless:=false]
        [camera:=true] [lidar:=true] [foxglove:=true] [record:=false] [cm_rate:=500]
        [world:=<path to .sdf>] [armature:=true] [camera_rate:=15] [lidar_rate:=10]

Sequence: Gazebo with the world, robot_state_publisher -> spawn the G1 (gz_ros2_control
starts controller_manager with the PD HAL) -> controller spawners: broadcasters, the initial
activation set of the locomotion mode as one group, inactive controllers -> ros_gz_bridge,
the TF of the locomotion mode (hl_state_estimation), Foxglove and the recorder.

P0 provides locomotion mode L0 'pinned'; L1 'planar' arrives in P2, L2/L3 in P3.
"""

import pathlib
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, EmitEvent,
                            ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro
import yaml

LOCOMOTION_MODES = ('pinned',)
TRUE = ('true', '1', 'yes')


def share(package):
    return pathlib.Path(get_package_share_directory(package))


def flag(context, name):
    return context.launch_configurations[name].lower() in TRUE


def spawner(*arguments):
    return Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=[*arguments, '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '120', '--switch-timeout', '30'])


def launch_setup(context):
    cfg = context.launch_configurations
    mode = cfg['locomotion_mode']
    if mode not in LOCOMOTION_MODES:
        raise RuntimeError(
            f"locomotion_mode '{mode}' is not available yet: use one of {LOCOMOTION_MODES}")
    headless = flag(context, 'headless')
    world = pathlib.Path(cfg['world'])
    world_name = ET.parse(world).getroot().find('world').get('name')

    activation = yaml.safe_load(
        (share('hl_control') / 'config' / 'activation_sets.yaml').read_text())[mode]
    controllers_file = share('hl_control') / 'config' / activation['controllers_file']

    # The controller_manager rate is a launch argument; it overrides controllers_file.
    workdir = pathlib.Path(tempfile.mkdtemp(prefix='hl_sim_'))
    overrides = workdir / 'controller_manager_overrides.yaml'
    overrides.write_text(yaml.safe_dump(
        {'controller_manager': {'ros__parameters': {'update_rate': int(cfg['cm_rate'])}}}))

    xacro_args = {
        'variant': 'pinned', 'sim': 'true', 'armature': cfg['armature'],
        'camera': cfg['camera'], 'lidar': cfg['lidar'],
        'camera_rate': cfg['camera_rate'], 'lidar_rate': cfg['lidar_rate'],
        'controllers_file': str(controllers_file), 'controllers_overrides': str(overrides),
        'pelvis_height': cfg['pelvis_height'],
    }
    model = str(share('hl_description') / 'urdf' / 'g1.urdf.xacro')
    # robot_state_publisher gets the robot without the world weld: the TF chain
    # odom -> base_footprint -> pelvis belongs to hl_state_estimation (architecture §7.2).
    robot_description = xacro.process_file(
        model, mappings={**xacro_args, 'world_attachment': 'false'}).toxml()
    spawn_file = workdir / 'g1_spawn.urdf'
    spawn_file.write_text(xacro.process_file(
        model, mappings={**xacro_args, 'world_attachment': 'true'}).toxml())

    # gz is started directly rather than through ros_gz_sim's gz_sim.launch.py, which wraps it
    # in a shell: the shell does not forward SIGINT, so the server outlived every shutdown.
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-v', '2', str(world), '--force-version', '8',
             *(['-s', '--headless-rendering'] if headless else [])],
        output='screen', sigterm_timeout='10', sigkill_timeout='10',
        on_exit=[EmitEvent(event=Shutdown(reason='gz sim exited'))])

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True,
                     'publish_frequency': 50.0}])

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-world', world_name, '-name', 'g1', '-file', str(spawn_file)])

    initial_set = activation['sets'][activation['initial']]
    controllers = [
        spawner('joint_state_broadcaster'),
        # The IMU is published as /imu/data, like the real robot's low-state IMU (§7.1).
        spawner('imu_sensor_broadcaster', '--controller-ros-args',
                '-r /imu_sensor_broadcaster/imu:=/imu/data'),
        # One switch activates the whole set, so no joint is ever left without an owner.
        spawner(*initial_set, '--activate-as-group'),
    ]
    if activation.get('inactive'):
        controllers.append(spawner(*activation['inactive'], '--inactive'))

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': str(share('hl_gazebo') / 'config' / 'bridge.yaml')}])

    # Always pass the height: an included launch file sees this file's (empty) default.
    postures = yaml.safe_load(
        (share('hl_description') / 'config' / 'postures.yaml').read_text())
    pelvis_height = cfg['pelvis_height'] or repr(float(postures['pinned']['pelvis_height']))
    tf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(share('hl_state_estimation') / 'launch' / f'{mode}_tf.launch.py')),
        launch_arguments={'pelvis_height': pelvis_height}.items())

    actions = [
        AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH', str(share('hl_description').parent)),  # package:// meshes
        gazebo, robot_state_publisher, spawn, bridge, tf,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=controllers)),
    ]
    if flag(context, 'foxglove'):
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(share('hl_monitoring') / 'launch' / 'foxglove.launch.py'))))
    if flag(context, 'record'):
        actions.append(ExecuteProcess(
            cmd=['ros2', 'run', 'hl_monitoring', 'record_trial.py', '--profile', 'p0',
                 '--label', cfg['record_label'], '--locomotion-mode', mode],
            output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('locomotion_mode', default_value='pinned',
                              description=f'One of {LOCOMOTION_MODES} (P0)'),
        DeclareLaunchArgument(
            'world', default_value=str(share('hl_gazebo') / 'worlds' / 'cell.sdf')),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false'],
                              description='Server only, with headless (EGL) rendering'),
        DeclareLaunchArgument('camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('lidar', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('camera_rate', default_value='15', description='Hz'),
        DeclareLaunchArgument('lidar_rate', default_value='10', description='Hz'),
        DeclareLaunchArgument('armature', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument(
            'pelvis_height', default_value='',
            description='Pinned pelvis height [m]; empty: hl_description/config/postures.yaml'),
        DeclareLaunchArgument('cm_rate', default_value='500',
                              description='controller_manager update rate [Hz]'),
        DeclareLaunchArgument('foxglove', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('record', default_value='false', choices=['true', 'false'],
                              description='Record an MCAP trial (hl_monitoring)'),
        DeclareLaunchArgument('record_label', default_value='sim'),
        OpaqueFunction(function=launch_setup),
    ])
