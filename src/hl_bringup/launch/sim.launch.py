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
        [scenario:=p1_cell] [seed:=0] [grasp_assist:=true] [world:=<path to .sdf>] [posture:=]
        [media_camera:=false]
        [camera:=true] [lidar:=true] [foxglove:=true] [record:=false] [cm_rate:=500]
        [armature:=true] [camera_rate:=15] [lidar_rate:=10]

World: by default hl_gazebo renders the seeded scenario `scenario` (config/<scenario>.yaml) for
`seed` into a temporary directory and publishes its record, latched, on /hl/sim/scenario. A
`world` path replaces the scenario (for example the P0 cell, hl_gazebo/worlds/cell.sdf).
The robot spawns in `posture` (hl_description config/postures.yaml); empty means the scenario's
robot_posture, or 'stand' for a world given by path.

Sequence: Gazebo with the world, robot_state_publisher -> spawn the G1 (gz_ros2_control
starts controller_manager with the PD HAL) -> controller spawners:
broadcasters, the initial activation set of the locomotion mode as one group, inactive
controllers -> ros_gz_bridge, the TF of the locomotion mode (hl_state_estimation), Foxglove and
the recorder. With a scenario, hl_gazebo's scenario publisher and grasp assist start too.

Locomotion mode L0 'pinned' is available; L1 'planar' arrives in P2, L2/L3 in P3.
"""

import pathlib
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from hl_gazebo import scenario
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
    workdir = pathlib.Path(tempfile.mkdtemp(prefix='hl_sim_'))
    scenario_file = None
    posture = 'stand'
    if cfg['world']:
        world = pathlib.Path(cfg['world'])
    elif cfg['scenario']:
        world, record = scenario.write(int(cfg['seed']), workdir, cfg['scenario'],
                                       media_camera=flag(context, 'media_camera'))
        scenario_file = workdir / 'scenario.yaml'
        posture = scenario.load_config(cfg['scenario'])[0].get('robot_posture', posture)
    else:
        raise RuntimeError('set either scenario or world')
    world_name = ET.parse(world).getroot().find('world').get('name')

    activation = yaml.safe_load(
        (share('hl_control') / 'config' / 'activation_sets.yaml').read_text())[mode]
    controllers_file = share('hl_control') / 'config' / activation['controllers_file']

    # The controller_manager rate is a launch argument; it overrides controllers_file.
    overrides = workdir / 'controller_manager_overrides.yaml'
    overrides.write_text(yaml.safe_dump(
        {'controller_manager': {'ros__parameters': {'update_rate': int(cfg['cm_rate'])}}}))

    # The stiff P1 arm gains apply to both grasp modes unless arm_gains:=default.
    gain_file = (str(share('hl_description') / 'config' / 'p1_gains.yaml')
                 if flag(context, 'p1_stack') and cfg['arm_gains'] == 'p1' else '')
    xacro_args = {
        'gain_overrides': gain_file,
        'variant': 'pinned', 'sim': 'true', 'armature': cfg['armature'],
        'camera': cfg['camera'], 'lidar': cfg['lidar'],
        'camera_rate': cfg['camera_rate'], 'lidar_rate': cfg['lidar_rate'],
        'controllers_file': str(controllers_file), 'controllers_overrides': str(overrides),
        'pelvis_height': cfg['pelvis_height'],
        'posture': cfg['posture'] or posture,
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
        # Claim all joints before starting broadcasters or the P1 stack. This keeps the robot
        # under the configured freeze controller while the remaining controllers load.
        spawner(*initial_set, '--activate-as-group'),
        spawner('joint_state_broadcaster'),
        # The IMU is published as /imu/data, like the real robot's low-state IMU (§7.1).
        spawner('imu_sensor_broadcaster', '--controller-ros-args',
                '-r /imu_sensor_broadcaster/imu:=/imu/data'),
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

    def continue_after_success(next_actions):
        def _continue(event, _context):
            if event.returncode != 0:
                return [EmitEvent(event=Shutdown(
                    reason=f'controller startup process failed with status {event.returncode}'))]
            return next_actions
        return _continue

    controller_events = [RegisterEventHandler(OnProcessExit(
        target_action=spawn,
        on_exit=continue_after_success([controllers[0]])))]
    controller_events.extend(RegisterEventHandler(OnProcessExit(
        target_action=current,
        on_exit=continue_after_success([following])))
        for current, following in zip(controllers, controllers[1:]))

    actions = [
        AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH', str(share('hl_description').parent)),  # package:// meshes
        gazebo, robot_state_publisher, spawn, bridge, tf, *controller_events,
    ]
    if scenario_file:
        actions.append(Node(
            package='hl_gazebo', executable='scenario_publisher.py', output='screen',
            parameters=[{'scenario_file': str(scenario_file)}]))
    if scenario_file and flag(context, 'grasp_assist'):
        actions.append(Node(
            package='hl_gazebo', executable='grasp_assist.py', output='screen',
            parameters=[{'world': world_name, 'box': record.box.name}]))
    if flag(context, 'p1_stack'):
        p1_actions = [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                str(share('hl_moveit_config') / 'launch' / 'move_group.launch.py'))),
            Node(
                package='hl_manipulation',
                executable='manipulation_server.py',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'default_grasp_mode': cfg['grasp_mode'],
                    'gain_overrides': gain_file,
                    'ik_seed': int(cfg['ik_seed']),
                    'ik_seed_pick_lift': int(cfg['ik_seed_pick_lift']),
                    'ik_seed_place_carry': int(cfg['ik_seed_place_carry']),
                }, *([cfg['manipulation_params']] if cfg['manipulation_params'] else [])],
            ),
            Node(
                package='hl_perception',
                executable='object_pose_source.py',
                output='screen',
                parameters=[{'use_sim_time': True, 'source': cfg['object_source']}],
            ),
            Node(
                package='hl_safety',
                executable='safety_supervisor.py',
                output='screen',
                parameters=[{'use_sim_time': True}],
            ),
            Node(
                package='hl_orchestration',
                executable='mission_manager',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'default_grasp_mode': cfg['grasp_mode'],
                    'groot_enabled': flag(context, 'groot2'),
                }],
            ),
            Node(
                package='hl_monitoring',
                executable='kpi_logger.py',
                output='screen',
                parameters=[{
                    'default_grasp_mode': cfg['grasp_mode'],
                    'object_source': cfg['object_source'],
                    'output_dir': cfg['kpi_output'],
                }],
            ),
        ]
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=controllers[-1],
            on_exit=continue_after_success(p1_actions))))
    if scenario_file and flag(context, 'media_camera'):
        actions.append(Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='media_camera_bridge',
            arguments=['/media_camera/image@sensor_msgs/msg/Image[gz.msgs.Image'],
            remappings=[('/media_camera/image', '/hl/media_camera/image_raw')]))
    if flag(context, 'foxglove'):
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(share('hl_monitoring') / 'launch' / 'foxglove.launch.py'))))
    if flag(context, 'record'):
        recorder = Path(get_package_prefix('hl_monitoring')) / 'lib' / 'hl_monitoring' / \
            'record_trial.py'
        actions.append(ExecuteProcess(
            cmd=[str(recorder), '--profile', cfg['record_profile'], '--label',
                 cfg['record_label'], '--locomotion-mode', mode, '--seed', cfg['seed'],
                 '--output', cfg['record_output']],
            output='screen', sigterm_timeout='40', sigkill_timeout='5'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('locomotion_mode', default_value='pinned',
                              description=f'One of {LOCOMOTION_MODES} (P0)'),
        DeclareLaunchArgument('scenario', default_value='p1_cell',
                              description='hl_gazebo scenario rendered for the seed'),
        DeclareLaunchArgument('seed', default_value='0', description='Scenario seed'),
        DeclareLaunchArgument('world', default_value='',
                              description='World file that replaces the scenario'),
        DeclareLaunchArgument('media_camera', default_value='false', choices=['true', 'false'],
                              description='Third-person camera of the scenario on '
                                          '/hl/media_camera/image_raw (for GIFs and videos)'),
        DeclareLaunchArgument('posture', default_value='',
                              description="Spawn posture; empty: the scenario's or 'stand'"),
        DeclareLaunchArgument('grasp_assist', default_value='true', choices=['true', 'false'],
                              description='Load the grasp assist for the scenario box'),
        DeclareLaunchArgument('p1_stack', default_value='false', choices=['true', 'false'],
                              description=(
                                  'Start MoveIt, manipulation, perception, safety, BT and KPI '
                                  'nodes')),
        DeclareLaunchArgument('object_source', default_value='sim_ground_truth',
                              choices=['sim_ground_truth', 'fiducial']),
        DeclareLaunchArgument('grasp_mode', default_value='assisted',
                              choices=['physics', 'assisted']),
        DeclareLaunchArgument('arm_gains', default_value='p1', choices=['p1', 'default'],
                              description='P1 stack: stiff hl_description/config/p1_gains.yaml '
                              'or the default motor gains'),
        DeclareLaunchArgument('manipulation_params', default_value='',
                              description='P1 stack: extra parameter file for the skill server'),
        DeclareLaunchArgument('ik_seed', default_value='42',
                              description='Deterministic seed for collision-aware IK search'),
        DeclareLaunchArgument('ik_seed_pick_lift', default_value='-1',
                              description='Optional IK seed for pick-lift; -1 uses ik_seed'),
        DeclareLaunchArgument('ik_seed_place_carry', default_value='-1',
                              description='Optional IK seed for place-carry; -1 uses ik_seed'),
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
        DeclareLaunchArgument('groot2', default_value='true', choices=['true', 'false'],
                              description='Publish the BT over the fixed Groot2 TCP port'),
        DeclareLaunchArgument('record', default_value='false', choices=['true', 'false'],
                              description='Record an MCAP trial (hl_monitoring)'),
        DeclareLaunchArgument('record_label', default_value='sim'),
        DeclareLaunchArgument('record_profile', default_value='p0'),
        DeclareLaunchArgument('record_output', default_value='data/bags'),
        DeclareLaunchArgument('kpi_output', default_value='data/kpi/p1'),
        OpaqueFunction(function=launch_setup),
    ])
