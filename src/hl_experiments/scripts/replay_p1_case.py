#!/usr/bin/env python3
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

"""Replay a saved P1 IK case or MoveIt request without launching Gazebo."""

import argparse
import copy
import json
import math
import os
import pathlib
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import coal
from hl_manipulation import robot_model
from hl_manipulation.collision import Obstacle
from hl_manipulation.ik_planner import IKPlanningError, solve_clear_ik
from hl_manipulation.kinematics import UPPER_BODY_JOINTS
import numpy as np
import pinocchio as pin


def _se3(record):
    return pin.SE3(np.asarray(record['rotation'], float),
                   np.asarray(record['translation'], float))


def _replay_ik(case, output, max_reseeds_override=None, seed_override=None):
    kin = robot_model.upper_body_kinematics()
    collision = robot_model.robot_collision()
    disabled = [frozenset(pair) for pair in case.get('disabled_collisions', [])]
    targets = {side: _se3(pose) for side, pose in case['targets'].items()}
    obstacles = [Obstacle(
        value['name'], np.asarray(value['size_m'], float), _se3(value['pose']))
        for value in case.get('collision_obstacles', [])]
    started = time.monotonic()
    feasible = False
    result_q = None
    reason = ''
    replay_error = None
    stats = {}
    ik_seed = int(case['seed'] if seed_override is None else seed_override)
    max_reseeds = (int(max_reseeds_override) if max_reseeds_override is not None
                   else int(case['max_reseeds']))
    try:
        result_q = solve_clear_ik(
            kin, collision, disabled, targets, case['start_q'],
            use_waist=case['use_waist'],
            free_normal_roll=case['free_normal_roll'],
            max_reseeds=max_reseeds,
            preferred_clearance=case['preferred_clearance_m'],
            collision_obstacles=obstacles,
            allowed_obstacle_links=case['allowed_obstacle_links'],
            minimum_joint_margins=case.get('minimum_joint_margins_rad'),
            nominal=case['nominal_q'], seed=ik_seed, stage=case['stage'],
            stats=stats)
        feasible = True
    except IKPlanningError as error:
        reason = str(error)
        replay_error = error.replay_case

    clearance_m = None
    if result_q is not None:
        positions = dict(zip(UPPER_BODY_JOINTS, result_q))
        distances = collision.self_collision_distances(positions, disabled)
        values = [distance for distance, _, _ in distances]
        for obstacle in obstacles:
            values.extend(distance for distance, link, _ in collision.distances(
                positions, [obstacle])
                if not any(touch_link in link
                           for touch_link in case['allowed_obstacle_links']))
        clearance_m = min(values, default=float('inf'))
    elif replay_error:
        clearance_m = replay_error.get('best_clearance_m')

    expected_outcome = case.get('outcome', 'failure')
    expected_pass = expected_outcome == 'pass'
    reproduced = (None if expected_outcome == 'pending'
                  else feasible == expected_pass)
    expected_clearance = case.get('best_clearance_m')
    if (reproduced is not None and not expected_pass and
            expected_clearance is not None and clearance_m is not None):
        reproduced = reproduced and math.isclose(
            clearance_m, float(expected_clearance), abs_tol=0.001, rel_tol=0.0)
    result = {
        'case_type': 'ik_clearance',
        'case_file': str(case['_path']),
        'stage': case['stage'],
        'expected_outcome': expected_outcome,
        'actual_outcome': 'pass' if feasible else 'failure',
        'max_reseeds': max_reseeds,
        'ik_seed': ik_seed,
        'initial_ik_attempts': stats.get('initial_ik_attempts', 0),
        'reseed_attempts': stats.get('reseed_attempts', 0),
        'feasible': feasible,
        'reproduced': reproduced,
        'failure_reason': reason,
        'minimum_clearance_m': clearance_m,
        'expected_minimum_clearance_m': expected_clearance,
        'elapsed_s': round(time.monotonic() - started, 6),
        'result_q': None if result_q is None else np.asarray(result_q, float).tolist(),
    }
    output.mkdir(parents=True, exist_ok=True)
    (output / 'replay.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2), flush=True)
    return result


def _normalize_ros_enum_fields(values):
    """Convert one-character enum fields from message_to_ordereddict to integers."""
    if isinstance(values, dict):
        for key, value in list(values.items()):
            if key == 'operation' and isinstance(value, str) and len(value) == 1:
                values[key] = ord(value)
            else:
                _normalize_ros_enum_fields(value)
    elif isinstance(values, list):
        for value in values:
            _normalize_ros_enum_fields(value)


def _message_pose(pose):
    x, y, z, w = pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w
    rotation = np.array([
        [1.0 - 2.0 * (y*y + z*z), 2.0 * (x*y - z*w), 2.0 * (x*z + y*w)],
        [2.0 * (x*y + z*w), 1.0 - 2.0 * (x*x + z*z), 2.0 * (y*z - x*w)],
        [2.0 * (x*z - y*w), 2.0 * (y*z + x*w), 1.0 - 2.0 * (x*x + y*y)],
    ])
    return pin.SE3(rotation, np.array([pose.position.x, pose.position.y, pose.position.z]))


def _collision_obstacles(scene):
    height = robot_model.pelvis_height()
    world = []
    for obj in scene.world.collision_objects:
        frame = obj.header.frame_id
        base = pin.SE3.Identity()
        if frame == 'pelvis':
            base.translation[2] = height
        elif frame not in ('', 'map'):
            continue
        object_pose = base * _message_pose(obj.pose)
        for primitive, pose in zip(obj.primitives, obj.primitive_poses):
            if primitive.type != primitive.BOX or len(primitive.dimensions) != 3:
                continue
            world.append(Obstacle(
                obj.id, np.asarray(primitive.dimensions, float),
                object_pose * _message_pose(pose)))

    attached = []
    for item in scene.robot_state.attached_collision_objects:
        obj = item.object
        object_pose = _message_pose(obj.pose)
        for primitive, pose in zip(obj.primitives, obj.primitive_poses):
            if primitive.type != primitive.BOX or len(primitive.dimensions) != 3:
                continue
            relative = object_pose * _message_pose(pose)
            attached.append((item.object.id, np.asarray(primitive.dimensions, float),
                             item.link_name, relative, set(item.touch_links)))
    return world, attached


def _allowed_matrix(scene):
    matrix = scene.allowed_collision_matrix
    allowed = set()
    for row_index, row in enumerate(matrix.entry_values):
        for column, enabled in enumerate(row.enabled):
            if enabled and column < len(matrix.entry_names):
                allowed.add((matrix.entry_names[row_index], matrix.entry_names[column]))
    return allowed


def _path_clearance(scene, trajectory, start_state):
    kin = robot_model.upper_body_kinematics()
    collision = robot_model.robot_collision()
    geometry_links = {
        item.name: collision.model.frames[item.parentFrame].name
        for item in collision.geometry.geometryObjects
    }
    config = pathlib.Path(get_package_share_directory('hl_moveit_config'))
    srdf_path = config / 'config' / 'g1.srdf'
    srdf = ET.parse(srdf_path).getroot()
    disabled = {frozenset((item.get('link1'), item.get('link2')))
                for item in srdf.findall('disable_collisions')}
    positions = dict(robot_model.posture('stand'))
    positions.update(dict(zip(start_state.name, start_state.position)))
    static, attached = _collision_obstacles(scene)
    allowed = _allowed_matrix(scene)

    def clearance_at(position_map):
        values = [distance for distance, _, _ in collision.self_collision_distances(
            position_map, disabled)]
        for obstacle in static:
            for distance, link, _ in collision.distances(position_map, [obstacle]):
                link_name = geometry_links.get(link, link)
                if (link_name, obstacle.name) not in allowed and \
                        (obstacle.name, link_name) not in allowed:
                    values.append(distance)
        q = kin.vector(position_map)
        for name, size, link_name, relative, touch_links in attached:
            moved_link = pin.SE3.Identity()
            moved_link.translation[2] = robot_model.pelvis_height()
            moved_link = moved_link * kin.frame(q, link_name)
            box_pose = moved_link * relative
            obstacle = Obstacle(name, size, box_pose)
            for distance, link, _ in collision.distances(position_map, [obstacle]):
                body_link = geometry_links.get(link, link)
                if body_link not in touch_links:
                    values.append(distance)
            # Check the carried box against each static cell box.
            box_transform = coal.Transform3s(box_pose.rotation, box_pose.translation)
            for cell_box in static:
                if (name, cell_box.name) in allowed or (cell_box.name, name) in allowed:
                    continue
                cell_transform = coal.Transform3s(cell_box.pose.rotation,
                                                  cell_box.pose.translation)
                request = coal.DistanceRequest()
                result = coal.DistanceResult()
                values.append(float(coal.distance(
                    coal.Box(*size), box_transform, coal.Box(*cell_box.size), cell_transform,
                    request, result)))
        return min(values, default=float('inf'))

    minimum = clearance_at(positions)
    names = list(trajectory.joint_names)
    previous = dict(positions)
    for point in trajectory.points:
        target = dict(previous)
        target.update(dict(zip(names, point.positions)))
        delta = max((abs(target.get(name, 0.0) - previous.get(name, 0.0))
                     for name in names), default=0.0)
        segments = max(1, min(20, math.ceil(delta / 0.05)))
        for step in range(1, segments + 1):
            alpha = step / segments
            sample = dict(previous)
            sample.update({name: previous.get(name, target[name]) +
                           alpha * (target[name] - previous.get(name, target[name]))
                           for name in names})
            minimum = min(minimum, clearance_at(sample))
        previous = target
    return minimum


def _stop_process(process):
    if process.poll() is not None:
        return
    try:
        process.send_signal(signal.SIGINT)
        process.wait(timeout=45.0)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            process.send_signal(signal.SIGTERM)
            process.wait(timeout=10.0)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            process.kill()
            process.wait(timeout=5.0)


def _replay_moveit(case, output, domain, repeats, planner_ids,
                   remove_attached_world_duplicates=False, motion_scale=None):
    from action_msgs.msg import GoalStatus
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import PlanningScene
    from moveit_msgs.srv import ApplyPlanningScene
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rosidl_runtime_py.set_message import set_message_fields
    from sensor_msgs.msg import JointState

    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(domain)
    env['GZ_PARTITION'] = f'p1_replay_{os.getpid()}_{domain}'
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    os.environ['GZ_PARTITION'] = env['GZ_PARTITION']
    output.mkdir(parents=True, exist_ok=True)
    launch_log = (output / 'move_group.log').open('w')
    launch = subprocess.Popen(
        ['ros2', 'launch', 'hl_moveit_config', 'replay_move_group.launch.py'],
        env=env, stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True, text=True)

    class ReplayNode(Node):
        def __init__(self):
            super().__init__('p1_moveit_replay')
            self.scene_client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
            self.action_client = ActionClient(self, MoveGroup, '/move_action')
            self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
            self.joint_state = JointState()
            self.joint_state.name = list(case['start_joint_state'].get('name', []))
            self.joint_state.position = list(case['start_joint_state'].get('position', []))
            self.joint_state.velocity = list(case['start_joint_state'].get('velocity', []))
            self.timer = self.create_timer(0.1, self.publish_state)

        def publish_state(self):
            self.joint_state.header.stamp = self.get_clock().now().to_msg()
            self.joint_pub.publish(self.joint_state)

        def wait_service(self, client, label):
            deadline = time.monotonic() + 90.0
            while time.monotonic() < deadline and launch.poll() is None:
                if client.wait_for_service(timeout_sec=1.0):
                    return
            raise RuntimeError(f'{label} did not become available')

        def spin_future(self, future, label, timeout=90.0):
            rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
            if not future.done():
                raise TimeoutError(f'{label} timed out')
            return future.result()

    result_rows = []
    node = None
    try:
        rclpy.init()
        node = ReplayNode()
        node.wait_service(node.scene_client, 'apply_planning_scene')
        if not node.action_client.wait_for_server(timeout_sec=90.0):
            raise RuntimeError('move_group action server did not become available')

        scene = PlanningScene()
        scene_data = copy.deepcopy(case['planning_scene'])
        _normalize_ros_enum_fields(scene_data)
        removed_duplicates = []
        if remove_attached_world_duplicates:
            attached_ids = {
                item.get('object', {}).get('id')
                for item in scene_data.get('robot_state', {}).get(
                    'attached_collision_objects', [])
            }
            world_objects = scene_data.get('world', {}).get('collision_objects', [])
            removed_duplicates = [obj.get('id') for obj in world_objects
                                  if obj.get('id') in attached_ids]
            scene_data['world']['collision_objects'] = [
                obj for obj in world_objects if obj.get('id') not in attached_ids]
        set_message_fields(scene, scene_data)
        scene.is_diff = False
        scene.robot_state.joint_state.name = node.joint_state.name
        scene.robot_state.joint_state.position = node.joint_state.position
        scene.robot_state.joint_state.velocity = node.joint_state.velocity
        scene.robot_state.is_diff = False
        apply = ApplyPlanningScene.Request()
        apply.scene = scene
        response = node.spin_future(node.scene_client.call_async(apply), 'planning scene apply')
        if not response.success:
            raise RuntimeError('move_group rejected the captured planning scene')

        request_data = case['request']
        original_planner = request_data.get('planner_id', '')
        selected_planners = planner_ids or [original_planner]
        for planner_id in selected_planners:
            for trial in range(repeats):
                goal = MoveGroup.Goal()
                set_message_fields(goal.request, copy.deepcopy(request_data))
                if motion_scale is not None:
                    goal.request.max_velocity_scaling_factor = motion_scale
                    goal.request.max_acceleration_scaling_factor = motion_scale
                goal.request.planner_id = planner_id
                goal.request.start_state = scene.robot_state
                goal.planning_options.plan_only = True
                goal.planning_options.replan = False
                goal.planning_options.planning_scene_diff = scene
                start = time.monotonic()
                sent = node.spin_future(node.action_client.send_goal_async(goal), 'goal response')
                if not sent.accepted:
                    raise RuntimeError('move_group rejected the replay goal')
                wrapped = node.spin_future(
                    sent.get_result_async(), 'planning result', timeout=120.0)
                elapsed = time.monotonic() - start
                code = int(wrapped.result.error_code.val)
                success = (wrapped.status == GoalStatus.STATUS_SUCCEEDED and code == 1)
                min_clearance = None
                if success:
                    min_clearance = _path_clearance(
                        scene, wrapped.result.planned_trajectory.joint_trajectory,
                        scene.robot_state.joint_state)
                result_rows.append({
                    'planner_id': planner_id, 'repeat': trial,
                    'success': success, 'error_code': code,
                    'planning_time_s': float(wrapped.result.planning_time),
                    'wall_time_s': round(elapsed, 6),
                    'minimum_clearance_m': min_clearance,
                    'trajectory_points': len(
                        wrapped.result.planned_trajectory.joint_trajectory.points),
                })
    finally:
        if node is not None:
            node.destroy_node()
            rclpy.shutdown()
        _stop_process(launch)
        launch_log.close()

    expected_success = case.get('outcome') == 'pass'
    summary = {
        'case_type': 'moveit',
        'case_file': str(case['_path']),
        'removed_attached_world_duplicates': removed_duplicates,
        'motion_scale_override': motion_scale,
        'saved_velocity_scale': case['request']['max_velocity_scaling_factor'],
        'saved_acceleration_scale': case['request']['max_acceleration_scaling_factor'],
        'expected_outcome': case.get('outcome'),
        'repeats': repeats,
        'results': result_rows,
        'success_count': sum(row['success'] for row in result_rows),
        'mean_planning_time_s': (float(np.mean([row['planning_time_s'] for row in result_rows]))
                                 if result_rows else None),
        'mean_wall_time_s': (float(np.mean([row['wall_time_s'] for row in result_rows]))
                             if result_rows else None),
        'minimum_clearance_m': min(
            (row['minimum_clearance_m'] for row in result_rows
             if row['minimum_clearance_m'] is not None), default=None),
        'reproduced': all(row['success'] == expected_success for row in result_rows),
        'outcome_consistency_rate': (sum(row['success'] == expected_success
                                         for row in result_rows) / len(result_rows)
                                     if result_rows else None),
    }
    (output / 'replay.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2), flush=True)
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case_file', type=pathlib.Path)
    parser.add_argument('--output', type=pathlib.Path, default=pathlib.Path('build/p1_replay'))
    parser.add_argument('--domain', type=int, default=120)
    parser.add_argument('--repeats', type=int, default=1)
    parser.add_argument('--max-reseeds', type=int,
                        help='override the saved IK reseed limit for a budget comparison')
    parser.add_argument('--ik-seed', type=int,
                        help='override the saved IK seed for a deterministic search comparison')
    parser.add_argument('--motion-scale', type=float,
                        help='override both MoveIt scaling factors for a speed comparison')
    parser.add_argument('--planner-ids', default='',
                        help='comma-separated planner IDs; default replays the saved planner')
    parser.add_argument('--remove-attached-world-duplicates', action='store_true',
                        help='drop world objects whose IDs are also attached to the robot')
    args = parser.parse_args(argv)
    if args.motion_scale is not None and not 0. < args.motion_scale <= 1.:
        parser.error('--motion-scale must be in (0, 1]')
    if args.repeats < 1:
        parser.error('--repeats must be at least one')
    if args.max_reseeds is not None and args.max_reseeds < 1:
        parser.error('--max-reseeds must be at least one')
    job_started = time.monotonic()
    try:
        start_epoch = os.environ.get('P1_JOB_START_EPOCH')
        container_startup = (max(0.0, time.time() - float(start_epoch))
                             if start_epoch else 0.0)
    except ValueError:
        container_startup = 0.0
    try:
        queue_time = max(0.0, float(os.environ.get('P1_QUEUE_TIME_S', '0')))
    except ValueError:
        queue_time = 0.0
    case = json.loads(args.case_file.read_text())
    case['_path'] = str(args.case_file)
    planner_ids = [item.strip() for item in args.planner_ids.split(',') if item.strip()]
    if case.get('case_type') == 'ik_clearance':
        if args.motion_scale is not None:
            parser.error('--motion-scale requires a MoveIt request')
        result = _replay_ik(case, args.output, args.max_reseeds, args.ik_seed)
    elif case.get('case_type') == 'moveit':
        result = _replay_moveit(case, args.output, args.domain,
                                args.repeats, planner_ids,
                                args.remove_attached_world_duplicates, args.motion_scale)
    else:
        parser.error(f"unsupported replay case type: {case.get('case_type')!r}")
    worker_wall = time.monotonic() - job_started
    result.update({
        'snapshot_id': case.get('snapshot_id', ''),
        'worker_wall_s': round(worker_wall, 3),
        'container_startup_s': round(container_startup, 3),
        'queue_time_s': round(queue_time, 3),
        'elapsed_from_submit_s': round(worker_wall + container_startup + queue_time, 3),
    })
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / 'replay.json').write_text(json.dumps(result, indent=2) + '\n')
    return 0 if result['reproduced'] is not False else 1


if __name__ == '__main__':
    raise SystemExit(main())
