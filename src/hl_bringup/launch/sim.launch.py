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
        [media_camera:=false] [navigation:=false] [localization:=none] [obstacles:=0] [fault:=]
        [lighting:=fixed]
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
the recorder. With a scenario, hl_gazebo's scenario publisher and grasp assist start too, and Nav2
(hl_navigation) with navigation:=true. localization:=amcl (dynamic mode with Nav2 only) replaces
the fixed map -> odom with AMCL, which matches the LiDAR scan against the navigation map.

Locomotion modes: L0 'pinned' welds the robot at base_pose; L1 'planar' starts there and drives on
virtual joints from /cmd_vel, which the velocity gate of hl_navigation publishes. L2/L3 (walking)
arrive in P3.
"""

import pathlib
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from hl_gazebo import scenario
from hl_navigation import floor_map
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

LOCOMOTION_MODES = ('pinned', 'planar', 'dynamic')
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
    scenario_generated = False
    posture = 'stand'
    # m, in front of a station (hl_gazebo config/p2_warehouse.yaml)
    distances = {'viewing_distance': 0.5, 'checking_distance': 0.5, 'station_distance': 0.5}
    base_pose = [0.0, 0.0, 0.0]
    if cfg['world']:
        world = pathlib.Path(cfg['world'])
    elif cfg['scenario']:
        world, record = scenario.write(int(cfg['seed']), workdir, cfg['scenario'],
                                       media_camera=flag(context, 'media_camera'),
                                       obstacles=int(cfg['obstacles']),
                                       lighting=cfg['lighting'])
        scenario_file = workdir / 'scenario.yaml'
        scenario_generated = True
        cell = scenario.load_config(cfg['scenario'])[0]
        posture = cell.get('robot_posture', posture)
        distances = {name: float(cell.get(name, value)) for name, value in distances.items()}
        base_pose = record.start_pose
    elif mode == 'dynamic':
        world_name = 'p3_flat.sdf' if flag(context, 'camera') or flag(context, 'lidar') else \
            'p3_flat_control.sdf'
        world = share('hl_gazebo') / 'worlds' / world_name
    else:
        raise RuntimeError('set either scenario or world')
    if flag(context, 'station_mission') and not scenario_generated:
        # The P3 world has no generated scenario: a record names its stations.
        record_path = pathlib.Path(cfg['scenario_record']) if cfg['scenario_record'] else \
            share('hl_gazebo') / 'config' / 'p3_stations.yaml'
        if not record_path.is_file():
            raise RuntimeError(f'P3 station record does not exist: {record_path}')
        scenario_file = record_path.resolve()
    base_pose = cfg['base_pose'].split() or [repr(float(value)) for value in base_pose]
    world_name = ET.parse(world).getroot().find('world').get('name')

    activation = yaml.safe_load(
        (share('hl_control') / 'config' / 'activation_sets.yaml').read_text())[mode]
    controllers_file = share('hl_control') / 'config' / activation['controllers_file']

    # A second parameter file adds the controllers that only this mode has, and the
    # controller_manager rate, which is a launch argument.
    extra = {'controller_manager': {'ros__parameters': {}}}
    if 'extra_controllers_file' in activation:
        extra = yaml.safe_load((share('hl_control') / 'config' /
                                activation['extra_controllers_file']).read_text())
    if mode == 'dynamic':
        policy_yaml = (share('hl_control') / 'policies' / 'Velocity-G1-History-v0' /
                       'agile_velocity.yaml')
        extra['policy_controller']['ros__parameters']['policy_yaml'] = str(policy_yaml)
        extra['policy_controller']['ros__parameters']['policy_gain_scale'] = float(
            cfg['policy_gain_scale'])
        contract = yaml.safe_load(policy_yaml.read_text())['models']['Velocity-G1-History-v0']
        output = next(item for item in contract['outputs'] if item['name'] == 'action_joint_pos')
        actuators = yaml.safe_load(
            (share('hl_description') / 'config' / 'joint_actuators.yaml').read_text())['joints']
        policy_joints = output['element_names'][0]
        extra['policy_controller']['ros__parameters']['fallback_kp'] = [
            float(actuators[joint]['kp']) for joint in policy_joints]
        extra['policy_controller']['ros__parameters']['fallback_kd'] = [
            float(actuators[joint]['kd']) for joint in policy_joints]
    extra['controller_manager']['ros__parameters']['update_rate'] = int(cfg['cm_rate'])
    overrides = workdir / 'controller_overrides.yaml'
    overrides.write_text(yaml.safe_dump(extra))

    # The stiff P1 arm gains apply to both grasp modes unless arm_gains:=default.
    # Arms that carry a box need the same stiffness: the default wrist gain would let it drop.
    carrying = cfg['posture'] in ('carry', 'carry_close')
    if float(cfg['payload_mass']) > 0.0 and not carrying:
        raise RuntimeError('payload_mass needs a carry posture, which the box is placed for')
    gain_file = (str(share('hl_description') / 'config' / 'p1_gains.yaml')
                 if (flag(context, 'mission_stack') or carrying) and cfg['arm_gains'] == 'p1'
                 else '')
    postures = yaml.safe_load(
        (share('hl_description') / 'config' / 'postures.yaml').read_text())
    pelvis_height = cfg['pelvis_height'] or repr(float(postures['pinned']['pelvis_height']))
    robot_variant = 'floating' if mode == 'dynamic' else mode
    xacro_args = {
        'gain_overrides': gain_file,
        'variant': robot_variant, 'sim': 'true', 'armature': cfg['armature'],
        'foot_contact_radius': cfg['foot_contact_radius'],
        'command_delay_steps': cfg['command_delay_steps'],
        'viscous_friction': cfg['viscous_friction'],
        'coulomb_friction': cfg['coulomb_friction'],
        'camera': cfg['camera'], 'lidar': cfg['lidar'],
        'camera_rate': cfg['camera_rate'], 'lidar_rate': cfg['lidar_rate'],
        'controllers_file': str(controllers_file), 'controllers_overrides': str(overrides),
        'pelvis_height': cfg['pelvis_height'],
        'base_pose': ' '.join(base_pose),
        'posture': cfg['posture'] or posture,
        'payload_mass': cfg['payload_mass'], 'payload_hands': cfg['payload_hands'],
    }
    model = str(share('hl_description') / 'urdf' / 'g1.urdf.xacro')
    spawned_robot = xacro.process_file(
        model, mappings={**xacro_args, 'world_attachment': 'true'}).toxml()
    spawn_file = workdir / 'g1_spawn.urdf'
    spawn_file.write_text(spawned_robot)
    # The TF chain odom -> base_footprint -> pelvis belongs to hl_state_estimation (architecture
    # §7.2). robot_state_publisher therefore gets the pinned robot without its world weld. It may
    # keep the virtual joints of the planar robot: their states are not on /joint_states, so it
    # publishes no TF for them. The HAL needs them, because controller_manager reads its joints
    # from the same /robot_description.
    robot_description = spawned_robot if mode == 'planar' else xacro.process_file(
        model, mappings={**xacro_args, 'world_attachment': 'false'}).toxml()

    # gz is started directly rather than through ros_gz_sim's gz_sim.launch.py, which wraps it
    # in a shell: the shell does not forward SIGINT, so the server outlived every shutdown.
    gazebo_env = {}
    if mode == 'dynamic' and headless and (flag(context, 'camera') or flag(context, 'lidar')):
        render_prefix = pathlib.Path(get_package_prefix('gz_rendering_vendor'))
        render_plugin_candidates = (
            render_prefix / 'opt/gz_rendering_vendor/lib/gz-rendering-8/engine-plugins',
            render_prefix / 'lib/gz-rendering-8/engine-plugins',
        )
        render_plugin_path = next(
            (path for path in render_plugin_candidates if path.is_dir()), None)
        if render_plugin_path is not None:
            gazebo_env['GZ_RENDERING_PLUGIN_PATH'] = str(render_plugin_path)
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-v', '2', str(world), '--force-version', '8',
             *(['-s'] + (['--headless-rendering']
                         if flag(context, 'camera') or flag(context, 'lidar') else [])
               if headless else [])],
        additional_env=gazebo_env,
        output='screen', sigterm_timeout='10', sigkill_timeout='10',
        on_exit=[EmitEvent(event=Shutdown(reason='gz sim exited'))])

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True,
                     'publish_frequency': 50.0}])

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-world', world_name, '-name', 'g1', '-file', str(spawn_file),
                   *(['-z', pelvis_height] if mode == 'dynamic' else [])])
    support_spawn = None
    if mode == 'dynamic':
        support_spawn = Node(
            package='ros_gz_sim', executable='create', output='screen',
            arguments=['-world', world_name, '-name', 'pelvis_support',
                       '-file', str(share('hl_gazebo') / 'models' / 'p3_pelvis_support.sdf'),
                       '-z', pelvis_height])

    initial_set = activation['sets'][activation['initial']]
    controllers = [
        # Claim all joints before starting broadcasters or the mission stack. This keeps the robot
        # under the configured freeze controller while the remaining controllers load.
        spawner(*initial_set, '--activate-as-group'),
        spawner('joint_state_broadcaster'),
        # The IMU is published as /imu/data, like the real robot's low-state IMU (§7.1).
        spawner('imu_sensor_broadcaster', '--controller-ros-args',
                '-r /imu_sensor_broadcaster/imu:=/imu/data'),
    ]
    controllers.extend(spawner(name) for name in activation['broadcasters']
                       if name not in ('joint_state_broadcaster', 'imu_sensor_broadcaster'))
    if activation.get('inactive'):
        controllers.append(spawner(*activation['inactive'], '--inactive'))

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': str(share('hl_gazebo') / 'config' / 'bridge.yaml')}])

    localization = cfg['localization']
    if localization == 'amcl' and (mode != 'dynamic' or not flag(context, 'navigation')):
        raise RuntimeError('localization:=amcl needs dynamic locomotion and navigation:=true')
    tf_arguments = {} if mode == 'dynamic' else {'pelvis_height': pelvis_height}
    if mode == 'dynamic':
        tf_arguments['state_estimator'] = cfg['state_estimator']
        tf_arguments['pelvis_height'] = pelvis_height
        tf_arguments['localization'] = localization
    if mode == 'pinned':
        tf_arguments.update(zip(('base_x', 'base_y', 'base_yaw'), base_pose))
    tf_launch = 'dynamic_tf.launch.py' if mode == 'dynamic' else f'{mode}_tf.launch.py'
    tf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(share('hl_state_estimation') / 'launch' / tf_launch)),
        launch_arguments=tf_arguments.items())

    def continue_after_success(next_actions):
        def _continue(event, _context):
            if event.returncode != 0:
                return [EmitEvent(event=Shutdown(
                    reason=f'controller startup process failed with status {event.returncode}'))]
            return next_actions
        return _continue

    controller_events = []
    if support_spawn:
        controller_events.append(RegisterEventHandler(OnProcessExit(
            target_action=spawn,
            on_exit=continue_after_success([support_spawn]))))
        controller_events.append(RegisterEventHandler(OnProcessExit(
            target_action=support_spawn,
            on_exit=continue_after_success([controllers[0]]))))
    else:
        controller_events.append(RegisterEventHandler(OnProcessExit(
            target_action=spawn,
            on_exit=continue_after_success([controllers[0]]))))
    controller_events.extend(RegisterEventHandler(OnProcessExit(
        target_action=current,
        on_exit=continue_after_success([following])))
        for current, following in zip(controllers, controllers[1:]))

    actions = [
        AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH', str(share('hl_description').parent)),  # package:// meshes
        gazebo, robot_state_publisher, spawn, bridge, tf, *controller_events,
    ]
    if mode != 'pinned':
        gate_parameters = [{'use_sim_time': True}]
        if mode == 'dynamic':
            gate_parameters.append(str(share('hl_navigation') / 'config' / 'gate_walking.yaml'))
        actions.append(Node(
            package='hl_navigation', executable='cmd_vel_gate', output='screen',
            parameters=gate_parameters))
    if scenario_file:
        actions.append(Node(
            package='hl_gazebo', executable='scenario_publisher.py', output='screen',
            parameters=[{'scenario_file': str(scenario_file)}]))
    if scenario_generated and flag(context, 'grasp_assist'):
        actions.append(Node(
            package='hl_gazebo', executable='grasp_assist.py', output='screen',
            parameters=[{'world': world_name, 'box': record.box.name}]))
    if cfg['fault']:
        actions.append(Node(
            package='hl_gazebo', executable='fault_injector.py', output='screen',
            parameters=[{'fault': cfg['fault'], 'seed': int(cfg['seed']), 'world': world_name}]))
    if flag(context, 'mission_stack'):
        stack = [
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
                    'lift_m': float(cfg['lift_m']),
                    # A walking robot pulls the lifted box in; far ahead, it drifts forward.
                    'carry_x_m': 0.24 if mode == 'dynamic' else 0.0,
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
                parameters=[{'locomotion_mode': mode}],
            ),
            Node(
                package='hl_orchestration',
                executable='mission_manager',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'bt_xml': cfg['mission'],
                    'default_grasp_mode': cfg['grasp_mode'],
                    **distances,
                    'slot_source': 'lidar' if localization == 'amcl' else 'map',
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
                    'locomotion_mode': mode,
                    'output_dir': cfg['kpi_output'],
                }],
            ),
        ]
        if localization == 'amcl':
            # AMCL places the robot too roughly to set a box down, so the slot is measured.
            stack.append(Node(
                package='hl_navigation', executable='station_fit.py', output='screen',
                parameters=[{'use_sim_time': True, 'scene': cfg['scenario']}],
            ))
        if mode != 'pinned':
            stack.append(Node(
                package='hl_locomotion_skills', executable='locomotion_server.py',
                output='screen',
                # The obstacle check reads the filtered LiDAR cloud of Nav2's launch.
                parameters=[{'clearance_check': flag(context, 'navigation'),
                             'walking': mode == 'dynamic',
                             # A walking approach may back off and walk in again, and each walk
                             # ends inside the window only about one time in three at the slot.
                             # A robot that is stuck fails after 3 s, so the limit can be long.
                             'approach_timeout': 180.0 if mode == 'dynamic' else 30.0}]))
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=controllers[-1],
            on_exit=continue_after_success(stack))))
    if flag(context, 'station_mission'):
        if mode != 'dynamic' or not flag(context, 'navigation'):
            raise RuntimeError('station_mission needs dynamic locomotion and navigation:=true')
        station_tree = str(share('hl_orchestration') / 'trees' / 'p3_stations.xml')
        mission_manager = Node(
            package='hl_orchestration', executable='mission_manager', output='screen',
            parameters=[{
                'use_sim_time': True,
                'bt_xml': station_tree,
                'default_grasp_mode': 'assisted',
                'groot_enabled': False,
            }])
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=controllers[-1],
            on_exit=continue_after_success([mission_manager]))))
    if flag(context, 'navigation'):
        if mode == 'pinned':
            raise RuntimeError('navigation needs a robot that moves')
        if not flag(context, 'lidar'):
            raise RuntimeError('navigation needs lidar:=true for its costmaps')
        if scenario_generated:
            config = scenario.load_config(cfg['scenario'])
            floor = floor_map.write(
                workdir, config[0]['floor'], scenario.furniture(config, record),
                scenario.floor_marks(config, record), hollow=localization == 'amcl')
        elif cfg['navigation_map']:
            floor = pathlib.Path(cfg['navigation_map']).expanduser().resolve()
            if not floor.is_file():
                raise RuntimeError(f'navigation map does not exist: {floor}')
        else:
            raise RuntimeError('navigation needs a scenario or navigation_map:=<map.yaml>')
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=controllers[-1],
            on_exit=continue_after_success([IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(share('hl_navigation') / 'launch' / 'navigation.launch.py')),
                launch_arguments={
                    'map': str(floor),
                    'localization': localization,
                    'cmd_vel_shaping': cfg['navigation_shaping'],
                    'arms': 'holding' if carrying else 'home',
                    'walking': 'true' if mode == 'dynamic' else 'false',
                    **({'params': cfg['navigation_params']} if cfg['navigation_params'] else {}),
                }.items())]))))
    if scenario_generated and flag(context, 'media_camera'):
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
                              description=f'One of {LOCOMOTION_MODES}'),
        DeclareLaunchArgument('state_estimator', default_value='ground_truth',
                              choices=['ground_truth', 'ekf'],
                              description='Dynamic odometry source; EKF is checked against GT'),
        DeclareLaunchArgument('scenario', default_value='p1_cell',
                              description='hl_gazebo scenario rendered for the seed'),
        DeclareLaunchArgument('navigation_map', default_value='',
                              description='Nav2 map.yaml for a world supplied with world:='),
        DeclareLaunchArgument('scenario_record', default_value='',
                              description='Record-only scenario YAML for station missions'),
        DeclareLaunchArgument('seed', default_value='0', description='Scenario seed'),
        DeclareLaunchArgument('world', default_value='',
                              description='World file that replaces the scenario'),
        DeclareLaunchArgument('media_camera', default_value='false', choices=['true', 'false'],
                              description='Third-person camera of the scenario on '
                                          '/hl/media_camera/image_raw (for GIFs and videos)'),
        DeclareLaunchArgument('posture', default_value='',
                              description="Spawn posture; empty: the scenario's or 'stand'"),
        DeclareLaunchArgument('payload_mass', default_value='0.0',
                              description='Mass of a box fixed in the hands [kg]; needs '
                                          'posture:=carry or carry_close'),
        DeclareLaunchArgument('payload_hands', default_value='both', choices=['both', 'right'],
                              description='The wrists that carry this box; the grasp assist '
                                          'holds a box by the right one only'),
        DeclareLaunchArgument('obstacles', default_value='0', choices=['0', '1', '2'],
                              description='Seeded obstacles in the way that are not on the map'),
        DeclareLaunchArgument('lighting', default_value='fixed', choices=['fixed', 'varied'],
                              description='varied: the seed draws the light (p2_warehouse)'),
        DeclareLaunchArgument('fault', default_value='',
                              description='Break one thing during a delivery: a name in '
                                          'hl_gazebo/faults.py'),
        DeclareLaunchArgument('navigation', default_value='false', choices=['true', 'false'],
                              description='Start Nav2 (hl_navigation)'),
        DeclareLaunchArgument('localization', default_value='none', choices=['none', 'amcl'],
                              description='map -> odom: fixed identity, or AMCL on the LiDAR'),
        DeclareLaunchArgument('navigation_shaping', default_value='false',
                              choices=['true', 'false'],
                              description='Shape P3 commands before collision monitoring'),
        DeclareLaunchArgument('station_mission', default_value='false',
                              choices=['true', 'false'],
                              description='Run the no-box P3 station BT after Nav2 starts'),
        DeclareLaunchArgument('navigation_params', default_value='',
                              description='Nav2 parameter file; empty: hl_navigation/config'),
        DeclareLaunchArgument('grasp_assist', default_value='true', choices=['true', 'false'],
                              description='Load the grasp assist for the scenario box'),
        DeclareLaunchArgument('mission_stack', default_value='false', choices=['true', 'false'],
                              description=(
                                  'Start MoveIt, manipulation, perception, safety, BT and KPI '
                                  'nodes')),
        DeclareLaunchArgument('mission', default_value='stationary_mission',
                              description='Mission stack: behaviour tree of hl_orchestration, by '
                              'name or path'),
        DeclareLaunchArgument('lift_m', default_value='0.10',
                              description='Mission stack: how far the pick lifts the box [m]'),
        DeclareLaunchArgument('object_source', default_value='sim_ground_truth',
                              choices=['sim_ground_truth', 'fiducial']),
        DeclareLaunchArgument('grasp_mode', default_value='assisted',
                              choices=['physics', 'assisted']),
        DeclareLaunchArgument('arm_gains', default_value='p1', choices=['p1', 'default'],
                              description='Mission stack: stiff '
                              'hl_description/config/p1_gains.yaml '
                              'or the default motor gains'),
        DeclareLaunchArgument('manipulation_params', default_value='',
                              description='Mission stack: extra parameter file for the '
                              'skill server'),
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
        DeclareLaunchArgument('policy_gain_scale', default_value='1.0',
                              description='Scale AGILE output kp/kd within [0.25, 2.0]'),
        DeclareLaunchArgument('foot_contact_radius', default_value='0.005',
                              description='Radius of each G1 ankle contact sphere [m]'),
        DeclareLaunchArgument('command_delay_steps', default_value='0',
                              description='PD HAL command delay in physics steps'),
        DeclareLaunchArgument('viscous_friction', default_value='0.0',
                              description='PD HAL viscous joint friction [N m s/rad]'),
        DeclareLaunchArgument('coulomb_friction', default_value='0.0',
                              description='PD HAL Coulomb joint friction [N m]'),
        DeclareLaunchArgument(
            'pelvis_height', default_value='',
            description='Pinned pelvis height [m]; empty: hl_description/config/postures.yaml'),
        DeclareLaunchArgument('base_pose', default_value='',
                              description='Where the pinned robot stands, or the planar robot '
                              'starts: "x y yaw" [m, rad]; empty: the scenario\'s start'),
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
