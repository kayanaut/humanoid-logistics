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
"""MoveIt-backed Pick, Place and SetPosture actions for the stationary P1 cell."""

import asyncio
import datetime
import json
import math
import os
import pathlib
import signal
import threading
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers, SwitchController
from geometry_msgs.msg import Pose
from hl_gazebo import scenario as scenario_lib
from hl_manipulation import robot_model
from hl_manipulation.collision import Obstacle
from hl_manipulation.contact import PHYSICS_GRASP
from hl_manipulation.ik_planner import IKPlanningError, solve_clear_ik
from hl_manipulation.kinematics import (assisted_approach_seed, assisted_palm_targets,
                                        palm_targets, SIDES, UPPER_BODY_JOINTS)
from hl_manipulation.moveit_executor import MoveItExecutor, MovePlanError
from hl_msgs.action import Pick, Place, SetPosture
from moveit_msgs.msg import (AllowedCollisionEntry, AttachedCollisionObject, CollisionObject,
                             PlanningScene, PlanningSceneComponents)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
import numpy as np
import pinocchio as pin
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Bool, Empty, String
from tf2_msgs.msg import TFMessage
import yaml

MAP_FRAME = 'map'
PLANNING_FRAME = 'pelvis'
TRAJECTORY = 'upper_body_trajectory_controller'
FREEZE = ['arms_freeze_controller', 'waist_yaw_freeze_controller']
# A single fixed grasp anchor keeps Gazebo's kinematic topology a tree. The other hand follows
# the same rigid-grasp IK targets without adding a second closed-chain constraint.
ASSIST_LINKS = ('right_wrist_yaw_link',)
ASSIST_TOUCH_LINKS = (
    'left_wrist_yaw_link', 'right_wrist_yaw_link',
    'left_wrist_pitch_link', 'right_wrist_pitch_link',
    'left_wrist_roll_link', 'right_wrist_roll_link',
    'left_rubber_hand', 'right_rubber_hand',
)
REFERENCE_LIMIT_MARGIN = 0.05  # rad, leaves room for trajectory tracking at the hard stops
SETTLED_JOINT_VELOCITY = 0.02  # rad/s, avoids planning while a loaded arm is still sagging
MINIMUM_HOLD_CLEARANCE = 0.02  # m above the measured grasp height before carrying
ASSISTED_WRIST_JOINT_MARGINS = {
    **{f'{side}_wrist_pitch_joint': 0.40 for side in ('left', 'right')},
    **{f'{side}_wrist_yaw_joint': 0.20 for side in ('left', 'right')},
}


def _quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def _matrix_quat(rotation):
    """Return xyzw from a rotation matrix, including near-180 degree rotations."""
    m = np.asarray(rotation, float)
    trace = float(np.trace(m))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        q = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s,
             (m[1, 0] - m[0, 1]) / s, 0.25 * s]
    else:
        i = int(np.argmax(np.diag(m)))
        if i == 0:
            s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
            q = [0.25 * s, (m[0, 1] + m[1, 0]) / s,
                 (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s]
        elif i == 1:
            s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
            q = [(m[0, 1] + m[1, 0]) / s, 0.25 * s,
                 (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s]
        else:
            s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
            q = [(m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s,
                 0.25 * s, (m[1, 0] - m[0, 1]) / s]
    return np.asarray(q, float) / np.linalg.norm(q)


def _pose_se3(pose):
    return pin.SE3(_quat_matrix(pose.orientation),
                   np.array([pose.position.x, pose.position.y, pose.position.z], float))


def _fill_pose(dst, transform):
    dst.position.x, dst.position.y, dst.position.z = map(float, transform.translation)
    q = _matrix_quat(transform.rotation)
    dst.orientation.x, dst.orientation.y, dst.orientation.z, dst.orientation.w = map(float, q)


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _yaw(q):
    return math.atan2(2.0 * (q.w*q.z + q.x*q.y),
                      1.0 - 2.0 * (q.y*q.y + q.z*q.z))


class ManipulationServer(Node):

    def __init__(self):
        super().__init__('hl_manipulation')
        self.declare_parameter('default_grasp_mode', 'assisted')
        self.declare_parameter('ik_seed', 42)
        self.declare_parameter('ik_seed_pick_lift', -1)
        self.declare_parameter('ik_seed_place_carry', -1)
        self.declare_parameter('approach_contact_offset', 0.0)
        self.declare_parameter('contact_offset', 0.0)
        self.declare_parameter('lift_contact_offset', PHYSICS_GRASP['lift_contact_offset'])
        self.declare_parameter('place_contact_offset', 0.01)
        self.declare_parameter('squeeze_m', PHYSICS_GRASP['squeeze_m'])
        self.declare_parameter('assisted_squeeze_m', 0.01)
        self.declare_parameter('squeeze_force_n', 40.0)
        self.declare_parameter('physics_use_waist', PHYSICS_GRASP['physics_use_waist'])
        self.declare_parameter('physics_free_roll', PHYSICS_GRASP['physics_free_roll'])
        self.declare_parameter('physics_roll_fallback', PHYSICS_GRASP['physics_roll_fallback'])
        self.declare_parameter('lift_m', 0.10)
        self.declare_parameter('mission_frame', MAP_FRAME)
        self.default_grasp_mode = str(self.get_parameter('default_grasp_mode').value)
        self.ik_seed = int(self.get_parameter('ik_seed').value)
        self.ik_seed_pick_lift = int(self.get_parameter('ik_seed_pick_lift').value)
        self.ik_seed_place_carry = int(self.get_parameter('ik_seed_place_carry').value)
        if (self.ik_seed < 0 or self.ik_seed_pick_lift < -1 or
                self.ik_seed_place_carry < -1):
            raise ValueError('IK seeds must be nonnegative; -1 selects the default seed')
        self.approach_contact_offset = float(
            self.get_parameter('approach_contact_offset').value)
        self.contact_offset = float(self.get_parameter('contact_offset').value)
        self.lift_contact_offset = float(self.get_parameter('lift_contact_offset').value)
        self.place_contact_offset = float(self.get_parameter('place_contact_offset').value)
        self.squeeze_m = float(self.get_parameter('squeeze_m').value)
        self.physics_use_waist = bool(self.get_parameter('physics_use_waist').value)
        self.physics_free_roll = bool(self.get_parameter('physics_free_roll').value)
        self.physics_roll_fallback = bool(self.get_parameter('physics_roll_fallback').value)
        self.physics_roll = self.physics_free_roll
        self.assisted_squeeze_m = float(self.get_parameter('assisted_squeeze_m').value)
        self.squeeze_force_n = float(self.get_parameter('squeeze_force_n').value)
        self.lift_m = float(self.get_parameter('lift_m').value)
        self.frame = str(self.get_parameter('mission_frame').value)
        if self.default_grasp_mode not in ('physics', 'assisted'):
            raise ValueError('default_grasp_mode must be physics or assisted')

        self.kin = robot_model.upper_body_kinematics()
        self.self_collision = robot_model.robot_collision()
        srdf_path = (get_package_share_directory('hl_moveit_config') + '/config/g1.srdf')
        srdf = ET.parse(srdf_path).getroot()
        self.disabled_self_collisions = {
            frozenset((item.get('link1'), item.get('link2')))
            for item in srdf.findall('disable_collisions')
        }
        self.kp = robot_model.default_kp(UPPER_BODY_JOINTS)
        gain_file = self.declare_parameter('gain_overrides', '').value
        if gain_file:
            overrides = yaml.safe_load(pathlib.Path(gain_file).read_text())['joints']
            for index, name in enumerate(UPPER_BODY_JOINTS):
                if name in overrides:
                    self.kp[index] = float(overrides[name]['kp'])
        self.joints = None
        self.joint_velocities = {}
        self._joint_state_version = 0
        self.scenario = None
        self.box_pose = None
        self.initial_box_pose = None
        self.assist_state = {}
        self.grasp_box_in_palm = None
        self.assist_box_in_link = None
        self.estop_engaged = False
        self._busy = False
        self._group = ReentrantCallbackGroup()
        # Node.executor is managed by rclpy when this node is added to an executor.
        # Keep the MoveIt action helper under a separate name.
        self.moveit = MoveItExecutor(self)
        self.ik_capture_index = 0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10,
                                 callback_group=self._group)
        self.create_subscription(String, '/hl/sim/scenario', self._on_scenario, latched,
                                 callback_group=self._group)
        self.create_subscription(TFMessage, '/hl/sim/ground_truth/poses', self._on_poses, 10,
                                 callback_group=self._group)
        self.create_subscription(String, '/hl/grasp_assist/state', self._on_assist, latched,
                                 callback_group=self._group)
        self.create_subscription(Bool, '/hl/safety/estop', self._on_estop, latched,
                                 callback_group=self._group)
        self.attach_pub = self.create_publisher(Empty, '/hl/grasp_assist/attach', 10)
        self.detach_pub = self.create_publisher(Empty, '/hl/grasp_assist/detach', 10)
        self.scene_client = self.create_client(ApplyPlanningScene, '/apply_planning_scene',
                                               callback_group=self._group)
        self.get_scene_client = self.create_client(GetPlanningScene, '/get_planning_scene',
                                                   callback_group=self._group)
        self.list_client = self.create_client(ListControllers,
                                              '/controller_manager/list_controllers',
                                              callback_group=self._group)
        self.switch_client = self.create_client(SwitchController,
                                                '/controller_manager/switch_controller',
                                                callback_group=self._group)

        self.pick_server = ActionServer(self, Pick, '/hl/manipulation/pick',
                                        self._pick, goal_callback=self._goal,
                                        cancel_callback=self._cancel, callback_group=self._group)
        self.place_server = ActionServer(self, Place, '/hl/manipulation/place',
                                         self._place, goal_callback=self._goal,
                                         cancel_callback=self._cancel, callback_group=self._group)
        self.posture_server = ActionServer(
            self, SetPosture, '/hl/manipulation/set_posture', self._set_posture,
            goal_callback=self._goal, cancel_callback=self._cancel,
            callback_group=self._group)
        self.get_logger().info(
            f'Manipulation actions ready; default grasp mode={self.default_grasp_mode}')

    def _on_joints(self, msg):
        self.joints = dict(zip(msg.name, msg.position))
        self.joint_velocities = dict(zip(msg.name, msg.velocity))
        self._joint_state_version += 1

    def _on_scenario(self, msg):
        data = yaml.safe_load(msg.data)
        data['box'] = scenario_lib.Box(**data['box'])
        self.scenario = scenario_lib.Scenario(**data)
        self.initial_box_pose = np.asarray(self.scenario.box.pose, float)

    def _on_poses(self, msg):
        box_name = self.scenario.box.name if self.scenario else 'box'
        for transform in msg.transforms:
            if transform.child_frame_id == box_name:
                t = transform.transform
                pose = Pose()
                pose.position.x = t.translation.x
                pose.position.y = t.translation.y
                pose.position.z = t.translation.z
                pose.orientation = t.rotation
                self.box_pose = pose

    def _on_assist(self, msg):
        if ':' in msg.data:
            link, state = msg.data.split(':', 1)
            self.assist_state[link] = state

    def _on_estop(self, msg):
        self.estop_engaged = bool(msg.data)

    def _goal(self, _request):
        if self._busy:
            return GoalResponse.REJECT
        if self._estop_engaged():
            return GoalResponse.REJECT
        self._busy = True
        return GoalResponse.ACCEPT

    def _cancel(self, _goal_handle):
        self.moveit.cancel_active()
        return CancelResponse.ACCEPT

    def _estop_engaged(self):
        return self.estop_engaged

    async def _finish(self, goal_handle, *, success, result, failure=''):
        result.success = bool(success)
        if hasattr(result, 'failure_reason'):
            result.failure_reason = str(failure)
        try:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            elif success:
                goal_handle.succeed()
            else:
                goal_handle.abort()
        finally:
            try:
                await self._set_trajectory_active(False)
            except Exception as error:  # noqa: BLE001
                self.get_logger().error(f'failed to return arms to freeze control: {error}')
            self._busy = False
        return result

    async def _wait(self, predicate, description, timeout=30.0):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not predicate():
            if time.monotonic() > deadline:
                raise TimeoutError(f'timed out waiting for {description}')
            time.sleep(0.05)

    async def _service_call(self, client, request, timeout=10.0):
        deadline = time.monotonic() + timeout
        while not client.service_is_ready():
            if time.monotonic() > deadline:
                raise TimeoutError(f'{client.srv_name} is unavailable')
            time.sleep(0.05)
        future = client.call_async(request)
        while not future.done():
            if time.monotonic() > deadline:
                raise TimeoutError(f'{client.srv_name} did not answer')
            time.sleep(0.02)
        response = future.result()
        if response is None:
            raise RuntimeError(f'{client.srv_name} returned no response')
        return response

    async def _set_trajectory_active(self, active):
        if not self.list_client.service_is_ready():
            await self._wait(self.list_client.service_is_ready,
                             'controller_manager list service', timeout=120.0)
        # Controller spawners are launched together with the mission stack. The mission action
        # can become visible before the inactive trajectory controller has finished loading.
        # Wait for it by name before attempting the strict ownership handoff.
        deadline = time.monotonic() + 120.0
        states = None
        while time.monotonic() < deadline:
            states = await self._service_call(self.list_client, ListControllers.Request())
            if any(item.name == TRAJECTORY for item in states.controller):
                break
            time.sleep(0.1)
        else:
            raise TimeoutError(f'{TRAJECTORY} did not finish loading')
        current = {item.name: item.state for item in states.controller}
        if active and current.get(TRAJECTORY) == 'active':
            return
        if not active and current.get(TRAJECTORY) != 'active':
            return
        request = SwitchController.Request()
        if active:
            request.activate_controllers = [TRAJECTORY]
            request.deactivate_controllers = FREEZE
        else:
            request.activate_controllers = FREEZE
            request.deactivate_controllers = [TRAJECTORY]
        request.strictness = SwitchController.Request.STRICT
        request.timeout.sec = 5
        response = await self._service_call(self.switch_client, request)
        if not response.ok:
            detail = getattr(response, 'error_string', '')
            raise RuntimeError('controller_manager refused the upper-body controller switch' +
                               (f': {detail}' if detail else ''))

    def _q(self):
        if self.joints is None:
            raise RuntimeError('joint states are not available')
        return np.array([self.joints[name] for name in UPPER_BODY_JOINTS], float)

    async def _wait_for_stable_q(self, *, timeout=8.0, tolerance=0.002,
                                 velocity_tolerance=SETTLED_JOINT_VELOCITY, samples=8):
        """Return a fresh joint vector after position and velocity settle."""
        deadline = time.monotonic() + timeout
        previous = None
        previous_version = -1
        stable_samples = 0
        while rclpy.ok() and time.monotonic() < deadline:
            version = self._joint_state_version
            if self.joints is not None and version != previous_version:
                current = self._q()
                velocities = np.asarray([
                    self.joint_velocities.get(name, float('inf'))
                    for name in UPPER_BODY_JOINTS
                ])
                settled = (np.all(np.isfinite(velocities)) and
                           np.max(np.abs(velocities)) <= velocity_tolerance)
                if (previous is not None and
                        np.max(np.abs(current - previous)) <= tolerance and settled):
                    stable_samples += 1
                    if stable_samples >= samples:
                        return current
                else:
                    stable_samples = 0
                previous = current
                previous_version = version
            time.sleep(0.01)
        raise TimeoutError('joint states did not settle before MoveIt planning')

    def _object_transform(self, pose, *, pelvis=True):
        transform = _pose_se3(pose)
        if pelvis:
            transform.translation[2] -= robot_model.pelvis_height()
        return transform

    def _scenario_record(self):
        if self.scenario is None:
            raise RuntimeError('/hl/sim/scenario has not arrived')
        return self.scenario

    def _collision_object(self, name, size, transform):
        obj = CollisionObject()
        obj.header.frame_id = PLANNING_FRAME
        obj.id = name
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [float(v) for v in size]
        pose = Pose()
        _fill_pose(pose, transform)
        obj.primitives.append(primitive)
        obj.primitive_poses.append(pose)
        obj.operation = CollisionObject.ADD
        return obj

    async def _allow_box_contacts(self, scene, box_name, support_contacts=()):
        if not self.get_scene_client.service_is_ready():
            await self._wait(self.get_scene_client.service_is_ready,
                             'move_group get_planning_scene service')
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        response = await self._service_call(self.get_scene_client, request)
        matrix = response.scene.allowed_collision_matrix
        names = list(matrix.entry_names)
        rows = list(matrix.entry_values)
        if len(rows) != len(names):
            raise RuntimeError('move_group returned a malformed allowed collision matrix')
        for row in rows:
            row.enabled = (list(row.enabled[:len(names)]) +
                           [False] * max(0, len(names) - len(row.enabled)))
        for name in [box_name, *support_contacts]:
            if name in names:
                continue
            for row in rows:
                row.enabled.append(False)
            new_row = AllowedCollisionEntry()
            new_row.enabled = [False] * (len(names) + 1)
            rows.append(new_row)
            names.append(name)

        box_index = names.index(box_name)
        for index, row in enumerate(rows):
            row.enabled[box_index] = False
            rows[box_index].enabled[index] = False
        touch_links = {'left_rubber_hand', 'right_rubber_hand',
                       'left_wrist_yaw_link', 'right_wrist_yaw_link',
                       'left_wrist_pitch_link', 'right_wrist_pitch_link',
                       'left_wrist_roll_link', 'right_wrist_roll_link'}
        for name in touch_links | set(support_contacts):
            if name not in names:
                continue
            index = names.index(name)
            rows[box_index].enabled[index] = True
            rows[index].enabled[box_index] = True
        matrix.entry_names = names
        matrix.entry_values = rows
        scene.allowed_collision_matrix = matrix

    async def _apply_scene(self, *, include_box=True, allow_box_contact=False,
                           attached=None, remove_box=False, support_contacts=()):
        record = self._scenario_record()
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        if attached:
            scene.robot_state.attached_collision_objects.append(attached)
        # Attaching a world object removes it from the world scene automatically. Sending a
        # second REMOVE for the same ID makes ApplyPlanningScene report failure in MoveIt.
        if remove_box and attached is None:
            removal = CollisionObject()
            removal.id = record.box.name
            removal.operation = CollisionObject.REMOVE
            scene.world.collision_objects.append(removal)
        else:
            static, box = robot_model.scenario_obstacles(record)
            world_to_pelvis_z = robot_model.pelvis_height()
            scene.world.collision_objects.extend(
                self._collision_object(f'cell_{i}_{ob.name.replace("/", "_")}', ob.size,
                                       self._world_to_pelvis(ob.pose, world_to_pelvis_z))
                for i, ob in enumerate(static))
            if include_box:
                scene.world.collision_objects.append(
                    self._collision_object(record.box.name, box.size,
                                           self._world_to_pelvis(box.pose,
                                                                 world_to_pelvis_z)))
        if allow_box_contact:
            await self._allow_box_contacts(scene, record.box.name, support_contacts)
        request = ApplyPlanningScene.Request()
        request.scene = scene
        response = await self._service_call(self.scene_client, request)
        if not response.success:
            raise RuntimeError('move_group refused the planning scene update')
        if attached:
            check = GetPlanningScene.Request()
            check.components.components = (
                PlanningSceneComponents.WORLD_OBJECT_GEOMETRY |
                PlanningSceneComponents.ROBOT_STATE |
                PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS |
                PlanningSceneComponents.ALLOWED_COLLISION_MATRIX |
                PlanningSceneComponents.LINK_PADDING_AND_SCALING)
            applied = await self._service_call(self.get_scene_client, check)
            world_ids = [obj.id for obj in applied.scene.world.collision_objects]
            attached_ids = [item.object.id
                            for item in applied.scene.robot_state.attached_collision_objects]
            attached_state = next(
                (item for item in applied.scene.robot_state.attached_collision_objects
                 if item.object.id == attached.object.id), None)
            matrix = applied.scene.allowed_collision_matrix
            names = list(matrix.entry_names)
            box_index = names.index(attached.object.id) if attached.object.id in names else -1
            allowed = []
            if box_index >= 0:
                allowed = [name for index, name in enumerate(names)
                           if matrix.entry_values[box_index].enabled[index]]
            joint_state = applied.scene.robot_state.joint_state
            measured = dict(zip(joint_state.name, joint_state.position))
            current_q = np.array([measured.get(name, np.nan) for name in UPPER_BODY_JOINTS])
            attached_world = None
            object_pose = primitive_pose = None
            moveit_torso_clearance = None
            if attached_state is not None and np.isfinite(current_q).all() and \
                    attached_state.object.primitive_poses:
                object_pose = _pose_se3(attached_state.object.pose)
                primitive_pose = _pose_se3(attached_state.object.primitive_poses[0])
                attached_world = (self.kin.frame(current_q, attached_state.link_name) *
                                  object_pose * primitive_pose)
                attached_world_map = attached_world.copy()
                attached_world_map.translation[2] += robot_model.pelvis_height()
                moveit_torso_clearance = self.self_collision.distances(
                    dict(zip(UPPER_BODY_JOINTS, current_q)),
                    [Obstacle(attached.object.id,
                              np.asarray(attached_state.object.primitives[0].dimensions),
                              attached_world_map)], links=('torso',))[0]
            torso_padding = [f'{item.link_name}:{item.padding:.4f}'
                             for item in applied.scene.link_padding
                             if 'torso' in item.link_name]
            object_frame = ('' if attached_state is None
                            else attached_state.object.header.frame_id)
            object_translation = (None if object_pose is None else
                                  np.round(object_pose.translation, 4).tolist())
            object_rotation = (None if object_pose is None else
                               np.round(object_pose.rotation, 3).tolist())
            primitive_translation = (None if primitive_pose is None else
                                     np.round(primitive_pose.translation, 4).tolist())
            dimensions = (None if attached_state is None or
                          not attached_state.object.primitives else
                          attached_state.object.primitives[0].dimensions)
            reconstructed_translation = (None if attached_world is None else
                                         np.round(attached_world.translation, 4).tolist())
            self.get_logger().info(
                f'attached planning scene: world={world_ids}, '
                f'attached={attached_ids}, allowed box contacts={allowed}, '
                f'object frame={object_frame}, object pose={object_translation}, '
                f'object rotation={object_rotation}, '
                f'primitive pose={primitive_translation}, dimensions={dimensions}, '
                f'torso padding={torso_padding}, '
                f'model torso clearance={moveit_torso_clearance}, '
                f'MoveIt q={np.round(current_q, 3).tolist()}, '
                f'manipulation q={np.round(self._q(), 3).tolist()}, '
                f'reconstructed pose={reconstructed_translation}')

    def _support_collision_names(self, record, *, table=False, shelf=False):
        static, _ = robot_model.scenario_obstacles(record)
        names = []
        for index, obstacle in enumerate(static):
            source = obstacle.name.lower()
            if ((table and 'table' in source and 'top_collision' in source) or
                    (shelf and 'truck_shelf' in source and 'deck_collision' in source)):
                names.append(f"cell_{index}_{obstacle.name.replace('/', '_')}")
        return names

    @staticmethod
    def _world_to_pelvis(transform, pelvis_height):
        """Convert a fixed-cell pose in map coordinates into the robot's pelvis frame."""
        pose = transform.copy()
        pose.translation[2] -= pelvis_height
        return pose

    def _box_pose(self, pose_stamped, allow_default=False):
        if pose_stamped.header.frame_id not in ('', self.frame):
            raise ValueError(f'expected object pose in {self.frame}, got '
                             f'{pose_stamped.header.frame_id}')
        point = pose_stamped.pose.position
        if (allow_default and not pose_stamped.header.frame_id and
                point.x == point.y == point.z == 0.0):
            if self.box_pose is None:
                raise RuntimeError('ground truth unavailable for an empty Pick goal')
            return self.box_pose
        return pose_stamped.pose

    def _size(self, vector, default=None):
        size = np.array([vector.x, vector.y, vector.z], float)
        if np.any(size <= 0.0) and default is not None:
            size = np.asarray(default, float)
        if np.any(size <= 0.0):
            raise ValueError('box size must be positive')
        return size

    def _references(self, q, *, mode, mass, center=None, squeezing=False,
                    attached_object=None, allowed_obstacle_links=()):
        palms = self.kin.palms(q)
        wrenches = {}
        for side in SIDES:
            rotation = palms[side].rotation
            force = (-self.squeeze_force_n * rotation[:, 2]
                     if squeezing and mode == 'physics' else np.zeros(3))
            wrenches[side] = np.concatenate([force, np.zeros(3)])
        if mass > 0 and center is not None:
            point_forces = [(link, np.asarray(center, float),
                             np.array([0.0, 0.0,
                                       -9.81 * mass / len(ASSIST_LINKS)]))
                            for link in ASSIST_LINKS]
        else:
            point_forces = []
        refs = self.kin.pd_setpoint(q, self.kp, wrenches, point_forces)
        reference_margins = np.full(q.shape, REFERENCE_LIMIT_MARGIN)
        if mode == 'assisted' and mass > 0.0:
            for name, margin in ASSISTED_WRIST_JOINT_MARGINS.items():
                reference_margins[UPPER_BODY_JOINTS.index(name)] = margin
        refs = np.clip(refs, self.kin.lower + reference_margins,
                       self.kin.upper - reference_margins)
        # A loaded PD loop settles at q when commanded to q + load / kp.
        # Re-solving the palm pose at the reference would cancel that bias.

        def clearance(positions):
            values = dict(zip(UPPER_BODY_JOINTS, positions))
            distances = self.self_collision.self_collision_distances(
                values, self.disabled_self_collisions)
            minimum = min((distance for distance, _, _ in distances), default=float('inf'))
            if attached_object is not None:
                name, size, link, relative_pose = attached_object
                obstacle_pose = self.kin.frame(positions, link) * relative_pose
                obstacle_pose.translation[2] += robot_model.pelvis_height()
                obstacle = Obstacle(name, np.asarray(size, float), obstacle_pose)
                for distance, robot_link, _ in self.self_collision.distances(
                        values, [obstacle]):
                    if not any(touch_link in robot_link
                               for touch_link in allowed_obstacle_links):
                        minimum = min(minimum, distance)
            return minimum

        minimum_clearance = 0.005
        if clearance(q) < minimum_clearance:
            collision_type = ('robot or attached-object' if attached_object is not None
                              else 'robot self-collision')
            raise MovePlanError(
                f'IK target is below the 0.005 m {collision_type} clearance')
        if clearance(refs) >= minimum_clearance:
            return refs

        # Gravity and contact compensation changes the joint goal after IK. Keep as much of
        # that compensation as possible while ensuring MoveIt receives a collision-free target.
        safe, unsafe = 0.0, 1.0
        for _ in range(18):
            scale = (safe + unsafe) / 2.0
            candidate = q + scale * (refs - q)
            if clearance(candidate) >= minimum_clearance:
                safe = scale
            else:
                unsafe = scale
        if safe <= 1e-3:
            collision_type = ('robot or attached object' if attached_object is not None
                              else 'robot body')
            raise MovePlanError(f'PD feed-forward target collides with the {collision_type}')
        clearance_description = ('robot and attached-object' if attached_object is not None
                                 else 'self-collision')
        self.get_logger().warning(f'limited PD feed-forward to {safe:.0%} to preserve '
                                  f'{clearance_description} clearance')
        return q + safe * (refs - q)

    def _physics_roll_options(self):
        """Palm-roll settings to try, in order, for a physics grasp."""
        if self.physics_free_roll:
            return (True,)
        return (False, True) if self.physics_roll_fallback else (False,)

    def _plan_physics_stages(self, stages, box_local, size, q, free_roll):
        """Solve the physics pick stages in order; raise MovePlanError if one fails."""
        plan = []
        for name, offsets, _progress in stages:
            q = self._ik(palm_targets(box_local, size, **offsets), q,
                         use_waist=self.physics_use_waist, free_normal_roll=free_roll,
                         max_reseeds=180, preferred_clearance=0.005, stage=f'pick_{name}')
            plan.append(q)
        return plan

    def _ik(self, targets, q0, *, use_waist=False, free_normal_roll=False,
            max_reseeds=180, preferred_clearance=0.005, collision_obstacles=(),
            allowed_obstacle_links=(), minimum_joint_margins=None, stage='ik'):
        started = time.monotonic()
        stage_seed = {
            'pick_lift': self.ik_seed_pick_lift,
            'place_carry': self.ik_seed_place_carry,
        }.get(stage, -1)
        ik_seed = stage_seed if stage_seed >= 0 else self.ik_seed
        q0 = np.asarray(q0, float)
        nominal = self.kin.vector(robot_model.posture('home'), q0)
        case = {
            'stage': stage,
            'targets': {
                side: {'translation': np.asarray(pose.translation, float).tolist(),
                       'rotation': np.asarray(pose.rotation, float).tolist()}
                for side, pose in targets.items()
            },
            'start_q': q0.tolist(),
            'nominal_q': np.asarray(nominal, float).tolist(),
            'use_waist': bool(use_waist),
            'free_normal_roll': free_normal_roll,
            'max_reseeds': int(max_reseeds),
            'seed': ik_seed,
            'preferred_clearance_m': float(preferred_clearance),
            'minimum_joint_margins_rad': {
                key: float(value) for key, value in (minimum_joint_margins or {}).items()},
            'allowed_obstacle_links': list(allowed_obstacle_links),
            'disabled_collisions': sorted(
                [sorted(pair) for pair in self.disabled_self_collisions]),
            'collision_obstacles': [
                {'name': obstacle.name,
                 'size_m': np.asarray(obstacle.size, float).tolist(),
                 'pose': {'translation': np.asarray(obstacle.pose.translation, float).tolist(),
                          'rotation': np.asarray(obstacle.pose.rotation, float).tolist()}}
                for obstacle in collision_obstacles],
            'ik_succeeded_before_clearance': None,
            'best_clearance_m': None,
            'best_q': None,
        }
        pending_path = self._save_ik_replay_case(case, '', outcome='pending')
        stats = {}
        try:
            result = solve_clear_ik(
                self.kin, self.self_collision, self.disabled_self_collisions,
                targets, q0, use_waist=use_waist,
                free_normal_roll=free_normal_roll, max_reseeds=max_reseeds,
                preferred_clearance=preferred_clearance,
                collision_obstacles=collision_obstacles,
                allowed_obstacle_links=allowed_obstacle_links,
                minimum_joint_margins=minimum_joint_margins,
                nominal=nominal, seed=ik_seed, stage=stage, stats=stats)
        except IKPlanningError as error:
            self._save_ik_replay_case(error.replay_case, str(error), outcome='failure')
            if pending_path is not None:
                pending_path.unlink(missing_ok=True)
            elapsed = time.monotonic() - started
            self.get_logger().info(
                f'P1_TIMING stage=ik elapsed_s={elapsed:.3f} outcome=failure stage_name={stage}')
            raise MovePlanError(str(error)) from error
        elapsed = time.monotonic() - started
        if pending_path is not None:
            if elapsed >= 2.0:
                case['ik_succeeded_before_clearance'] = True
                case['best_q'] = np.asarray(result, float).tolist()
                case.update(stats)
                self._save_ik_replay_case(case, '', outcome='pass')
            pending_path.unlink(missing_ok=True)
        self.get_logger().info(
            f'P1_TIMING stage=ik elapsed_s={elapsed:.3f} outcome=success stage_name={stage}')
        return result

    def _save_ik_replay_case(self, case, reason, *, outcome='failure'):
        capture_dir = self.moveit.capture_dir
        if not capture_dir:
            return None
        self.ik_capture_index += 1
        stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')
        path = pathlib.Path(capture_dir) / (
            f'ik_{outcome}_{self.ik_capture_index:03d}_{stamp}.json')
        payload = {
            'schema_version': 1,
            'case_type': 'ik_clearance',
            'recorded_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
            'snapshot_id': os.environ.get('HL_P1_SNAPSHOT_ID', ''),
            'outcome': outcome,
            'failure_reason': reason,
            **case,
        }
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(payload, indent=2) + '\n')
        self.get_logger().info(f'P1 replay case saved: {path} outcome={outcome}')
        return path

    async def _move_q(self, q, *, mode='physics', mass=0.0, center=None,
                      squeezing=False, goal_handle=None, attached_object=None,
                      allowed_obstacle_links=()):
        q = np.asarray(q, float)
        if goal_handle and goal_handle.is_cancel_requested:
            raise asyncio.CancelledError()
        if self._estop_engaged():
            raise RuntimeError('E-stop is engaged')
        refs = self._references(q, mode=mode, mass=mass, center=center,
                                squeezing=squeezing, attached_object=attached_object,
                                allowed_obstacle_links=allowed_obstacle_links)

        def attached_pose_world(positions):
            return self._attached_pose_world(positions, attached_object)

        if attached_object is not None:
            target_pose = attached_pose_world(q)
            reference_pose = attached_pose_world(refs)
            self.get_logger().info(
                f'attached box pose before execution: '
                f'target={np.round(target_pose.translation, 3).tolist()} m, '
                f'reference={np.round(reference_pose.translation, 3).tolist()} m')
        scale = 0.55 if mode == 'assisted' else 0.08
        result = await self.moveit.move(refs, planning_time=5.0, velocity_scale=scale)
        if result.error_code.val != 1:
            raise MovePlanError(f'MoveIt execution failed: {result.error_code.val}')
        actual_q = await self._wait_for_stable_q()
        if attached_object is not None:
            actual_pose = attached_pose_world(actual_q)
            self.get_logger().info(
                f'attached box pose after execution: '
                f'{np.round(actual_pose.translation, 3).tolist()} m')

    def _publish_feedback(self, handle, action_type, stage, progress, message):
        feedback = action_type.Feedback()
        feedback.stage = stage
        feedback.progress = float(progress)
        feedback.message = message
        handle.publish_feedback(feedback)

    async def _stage(self, handle, action_type, stage, progress, q, **kwargs):
        self._publish_feedback(handle, action_type, stage, progress,
                               f'planning and executing {stage}')
        await self._move_q(q, goal_handle=handle, **kwargs)

    async def _pick(self, handle):
        result = Pick.Result()
        mode = handle.request.grasp_mode or self.default_grasp_mode
        result.grasp_mode = mode
        try:
            if mode not in ('physics', 'assisted'):
                raise ValueError('grasp_mode must be physics or assisted')
            await self._wait(lambda: self.joints is not None and self.scenario is not None
                             and self.box_pose is not None,
                             'scenario, joint states and ground-truth box pose')
            record = self._scenario_record()
            size = self._size(handle.request.object_size, record.box.size)
            squeeze_target = (self.assisted_squeeze_m if mode == 'assisted' else self.squeeze_m)
            if mode == 'assisted' and 'attached' in self.assist_state.values():
                raise RuntimeError('cannot retry Pick while the box remains attached')
            object_pose = self._box_pose(handle.request.object_pose, allow_default=True)
            box_world = _pose_se3(object_pose)
            box_local = self._object_transform(object_pose)
            await self._apply_scene(
                include_box=True, allow_box_contact=True,
                support_contacts=self._support_collision_names(record, table=True, shelf=True))
            await self._set_trajectory_active(True)
            q = await self._wait_for_stable_q()
            stages = [
                ('above', {'standoff': 0.08, 'lift': 0.12,
                           'contact_offset': self.approach_contact_offset}, 0.10),
                ('pre_grasp', {'standoff': 0.05,
                               'contact_offset': self.approach_contact_offset}, 0.25),
                ('contact', {'contact_offset': self.contact_offset}, 0.40),
            ]
            if mode == 'physics':
                stages.append(('squeeze', {'squeeze': squeeze_target,
                                           'contact_offset': self.contact_offset}, 0.52))
            if mode == 'assisted':
                q = assisted_approach_seed()
                for name, offsets, progress in stages:
                    targets = assisted_palm_targets(box_local, size, **offsets)
                    q = self._ik(targets, q, use_waist=True, free_normal_roll=False,
                                 max_reseeds=1000,
                                 preferred_clearance=(0.015 if name == 'contact' else 0.005),
                                 stage=f'pick_{name}')
                    await self._stage(handle, Pick, name, progress, q, mode=mode,
                                      mass=0.0, center=None, squeezing=False)
            else:
                # Plan every physics stage before moving, so that a failed squeeze plan never
                # leaves the palms at the box. The fixed palm roll keeps the box level; a free
                # roll is the fallback when no fixed-roll plan keeps 5 mm self-clearance.
                options = self._physics_roll_options()
                for index, free_roll in enumerate(options):
                    try:
                        plan = self._plan_physics_stages(stages, box_local, size, q, free_roll)
                        break
                    except MovePlanError:
                        if index == len(options) - 1:
                            raise
                        self.get_logger().info('physics grasp: retrying with a free palm roll')
                self.physics_roll = free_roll
                for (name, _offsets, progress), q in zip(stages, plan):
                    await self._stage(handle, Pick, name, progress, q, mode=mode,
                                      mass=0.0, center=None,
                                      squeezing=(name == 'squeeze'))
            if mode == 'assisted':
                self.attach_pub.publish(Empty())
                await self._wait(lambda: all(self.assist_state.get(link) == 'attached'
                                             for link in ASSIST_LINKS),
                                 'assisted wrist attachment', timeout=15.0)
            actual_q = self._q()
            actual_box = (self._object_transform(self.box_pose)
                          if self.box_pose is not None else box_local)
            actual_box_world = actual_box.copy()
            actual_box_world.translation[2] += robot_model.pelvis_height()
            torso_clearance = self.self_collision.distances(
                dict(zip(UPPER_BODY_JOINTS, actual_q)),
                [Obstacle(record.box.name, np.asarray(size), actual_box_world)],
                links=('torso',))[0]
            self.get_logger().info(
                f'box pose at assisted contact in pelvis frame: '
                f'{np.round(actual_box.translation, 4).tolist()}, '
                f'orientation={np.round(actual_box.rotation, 3).tolist()}, '
                f'torso clearance={torso_clearance}')
            grasp_box_in_palm = {
                side: self.kin.palms(actual_q)[side].inverse() * actual_box
                for side in SIDES
            }
            lifted_pose = actual_box.copy()
            lifted_pose.translation[2] += self.lift_m
            if mode == 'assisted':
                # Both hands follow the measured grasp. Only the right wrist anchors the box.
                self.grasp_box_in_palm = grasp_box_in_palm
                lift_q = self._ik(
                    self._grasp_targets(actual_box, lift=self.lift_m), actual_q,
                    use_waist=True,
                    free_normal_roll=False, max_reseeds=1000,
                    collision_obstacles=(Obstacle(
                        record.box.name, np.asarray(size),
                        pin.SE3(lifted_pose.rotation,
                                lifted_pose.translation + np.array(
                                    [0.0, 0.0, robot_model.pelvis_height()]))),),
                    allowed_obstacle_links=ASSIST_TOUCH_LINKS,
                    minimum_joint_margins=ASSISTED_WRIST_JOINT_MARGINS,
                    stage='pick_lift')
            else:
                lift_q = self._ik(
                    palm_targets(lifted_pose, size, squeeze=squeeze_target,
                                 contact_offset=self.lift_contact_offset), actual_q,
                    use_waist=self.physics_use_waist,
                    free_normal_roll=self.physics_roll, stage='pick_lift')
            if mode == 'assisted':
                attached = self._attached_box(record.box.name, size, actual_box, actual_q)
                self.assist_box_in_link = self._attached_box_spec(
                    record.box.name, size, actual_box, actual_q)[3]
                await self._apply_scene(include_box=False, allow_box_contact=True,
                                        attached=attached, remove_box=True,
                                        support_contacts=self._support_collision_names(
                                            record, table=True, shelf=True))
            q = lift_q
            await self._stage(handle, Pick, 'lift', 0.70, q, mode=mode,
                              mass=record.box.mass, center=lifted_pose.translation,
                              squeezing=(mode == 'physics'),
                              attached_object=((record.box.name, np.asarray(size),
                                                'right_wrist_yaw_link',
                                                self.assist_box_in_link)
                                               if mode == 'assisted' else None),
                              allowed_obstacle_links=(ASSIST_TOUCH_LINKS
                                                      if mode == 'assisted' else ()))
            self._publish_feedback(handle, Pick, 'verify_hold', 0.85,
                                   'checking that the box stays lifted for two seconds')
            await self._verify_holding(actual_box_world.translation[2], timeout=20.0)
            held = _pose_se3(self.box_pose)
            tilt = math.degrees(math.acos(float(np.clip(
                held.rotation[:, 2] @ box_world.rotation[:, 2], -1.0, 1.0))))
            self.get_logger().info(
                f'P1_HELD mode={mode} '
                f'lift_m={held.translation[2] - actual_box_world.translation[2]:.4f} '
                f'tilt_deg={tilt:.2f} '
                f'free_roll={mode == "physics" and self.physics_roll}')
            result.is_holding = True
            _fill_pose(result.grasp_pose.pose, box_world)
            result.grasp_pose.header.frame_id = self.frame
            result = await self._finish(handle, success=True, result=result)
            return result
        except asyncio.CancelledError:
            result.failure_reason = 'canceled'
            return await self._finish(handle, success=False, result=result, failure='canceled')
        except Exception as error:  # noqa: BLE001 - all action failures become a defined result
            self.get_logger().error(f'Pick failed: {type(error).__name__}: {error}')
            return await self._finish(handle, success=False, result=result, failure=str(error))

    def _attached_box_spec(self, name, size, box_local, q):
        link = 'right_wrist_yaw_link'
        link_pose = self.kin.frame(q, link)
        relative = link_pose.inverse() * box_local
        return name, np.asarray(size, float), link, relative

    def _attached_pose_world(self, q, attached_object):
        _, _, link, relative_pose = attached_object
        pose = self.kin.frame(q, link) * relative_pose
        pose.translation[2] += robot_model.pelvis_height()
        return pose

    def _attached_box(self, name, size, box_local, q):
        name, size, link, relative = self._attached_box_spec(name, size, box_local, q)
        attached = AttachedCollisionObject()
        attached.link_name = link
        attached.touch_links = list(ASSIST_TOUCH_LINKS)
        obj = CollisionObject()
        obj.id = name
        obj.header.frame_id = link
        obj.operation = CollisionObject.ADD
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [float(v) for v in size]
        pose = Pose()
        _fill_pose(pose, relative)
        obj.primitives.append(primitive)
        obj.primitive_poses.append(pose)
        attached.object = obj
        return attached

    async def _verify_holding(self, initial_z, timeout=8.0):
        deadline = time.monotonic() + timeout
        above_since = None
        previous = self.box_pose
        maximum_z = float('-inf')
        while rclpy.ok():
            if time.monotonic() > deadline:
                raise RuntimeError(
                    f'is_holding failed: box reached {maximum_z:.3f} m; '
                    f'needed {initial_z + MINIMUM_HOLD_CLEARANCE:.3f} m for 2 s')
            pose = self.box_pose
            if pose is None or pose is previous:
                time.sleep(0.01)
                continue
            previous = pose
            maximum_z = max(maximum_z, float(pose.position.z))
            if pose.position.z >= initial_z + MINIMUM_HOLD_CLEARANCE:
                if above_since is None:
                    above_since = self.get_clock().now().nanoseconds
                elif self.get_clock().now().nanoseconds - above_since >= 2_000_000_000:
                    return
            else:
                above_since = None
            time.sleep(0.05)
        raise RuntimeError('ROS shut down while checking is_holding')

    def _grasp_targets(self, box_pose, *, lift=0.0):
        """Palm targets that preserve the box-to-palm transforms captured at grasp time."""
        if not self.grasp_box_in_palm:
            raise RuntimeError('no grasp transform is available for this box')
        target_box = box_pose.copy()
        target_box.translation[2] += lift
        return {side: target_box * self.grasp_box_in_palm[side].inverse()
                for side in SIDES}

    def _retreat_targets(self, q, distance=0.04, *, assisted=False):
        """Open angled assisted palms laterally without reaching past the shelf."""
        targets = self.kin.palms(q)
        for side in SIDES:
            target = targets[side].copy()
            if assisted:
                # The inward wrist angle gives the reverse normal a forward
                # component. Near full extension this makes retreat unreachable.
                outward = distance if side == 'left' else -distance
                target.translation += np.array([-0.01, outward, 0.0])
            else:
                target.translation -= distance * target.rotation[:, 2]
            targets[side] = target
        return targets

    async def _place(self, handle):
        result = Place.Result()
        mode = handle.request.grasp_mode or self.default_grasp_mode
        result.grasp_mode = mode
        try:
            if mode not in ('physics', 'assisted'):
                raise ValueError('grasp_mode must be physics or assisted')
            await self._wait(lambda: self.joints is not None and self.scenario is not None,
                             'scenario and joint states')
            record = self._scenario_record()
            if self.box_pose is None:
                raise RuntimeError('box ground truth is unavailable')
            size = self._size(handle.request.object_size, record.box.size)
            target_pose = self._box_pose(handle.request.target_pose, allow_default=False)
            target_local = self._object_transform(target_pose)
            await self._apply_scene(
                include_box=False, allow_box_contact=True,
                support_contacts=self._support_collision_names(record, table=True, shelf=True))
            await self._set_trajectory_active(True)
            q = await self._wait_for_stable_q()
            assisted_released = (mode == 'assisted' and all(
                self.assist_state.get(link) == 'detached' for link in ASSIST_LINKS))
            already_placed = assisted_released and self._pose_matches(self.box_pose, target_pose)
            if assisted_released and not already_placed:
                raise RuntimeError(
                    'assisted box is already released outside the target; regrasp recovery is '
                    'required')
            attached_object = None
            if mode == 'assisted' and not already_placed:
                link = 'right_wrist_yaw_link'
                if self.assist_box_in_link is None:
                    box_local = self._object_transform(self.box_pose)
                    self.assist_box_in_link = self._attached_box_spec(
                        record.box.name, size, box_local, q)[3]
                attached_object = (record.box.name, np.asarray(size), link,
                                   self.assist_box_in_link)
            squeeze_target = (self.assisted_squeeze_m
                              if mode == 'assisted' else self.squeeze_m)
            stages = [] if already_placed else [
                ('carry', {'lift': 0.08, 'squeeze': squeeze_target}, 0.15),
                ('above_slot', {'lift': 0.06, 'squeeze': squeeze_target}, 0.42),
                ('lower', {'squeeze': squeeze_target}, 0.65),
            ]
            for name, offsets, progress in stages:
                if mode == 'assisted':
                    targets = self._grasp_targets(target_local, lift=offsets.get('lift', 0.0))
                else:
                    targets = palm_targets(target_local, size, heading=math.atan2(
                        target_local.translation[1], target_local.translation[0]),
                        contact_offset=self.place_contact_offset, **offsets)
                collision_obstacles = ()
                if attached_object is not None:
                    box_target = target_local.copy()
                    box_target.translation[2] += offsets.get('lift', 0.0)
                    box_target.translation[2] += robot_model.pelvis_height()
                    collision_obstacles = (Obstacle(
                        record.box.name, np.asarray(size), box_target),)
                q = self._ik(
                    targets, q, use_waist=True,
                    free_normal_roll=(mode != 'assisted'),
                    collision_obstacles=collision_obstacles,
                    allowed_obstacle_links=(ASSIST_TOUCH_LINKS
                                            if attached_object else ()),
                    minimum_joint_margins=(ASSISTED_WRIST_JOINT_MARGINS
                                           if mode == 'assisted' else None),
                    stage=f'place_{name}')
                await self._stage(handle, Place, name, progress, q, mode=mode,
                                  mass=record.box.mass, center=target_local.translation,
                                  squeezing=True, attached_object=attached_object,
                                  allowed_obstacle_links=(ASSIST_TOUCH_LINKS
                                                          if attached_object else ()))
            if mode == 'assisted' and not already_placed:
                desired_world = _pose_se3(target_pose)
                for attempt in range(3):
                    actual_world = self._attached_pose_world(self._q(), attached_object)
                    position_error = desired_world.translation - actual_world.translation
                    desired_yaw = math.atan2(
                        desired_world.rotation[1, 0], desired_world.rotation[0, 0])
                    actual_yaw = math.atan2(
                        actual_world.rotation[1, 0], actual_world.rotation[0, 0])
                    yaw_error = _wrap(desired_yaw - actual_yaw)
                    if (np.linalg.norm(position_error) <= 0.015 and
                            abs(yaw_error) <= math.radians(2.0)):
                        break
                    corrected_world = desired_world.copy()
                    corrected_world.translation += 0.8 * position_error
                    corrected_yaw = desired_yaw + 0.8 * yaw_error
                    corrected_world.rotation = pin.rpy.rpyToMatrix(
                        0.0, 0.0, corrected_yaw)
                    corrected_local = self._world_to_pelvis(
                        corrected_world, robot_model.pelvis_height())
                    self.get_logger().info(
                        f'assist placement adjustment {attempt + 1}: '
                        f'position error={np.round(position_error, 3).tolist()} m, '
                        f'yaw error={math.degrees(yaw_error):.1f} degrees')
                    q = self._ik(
                        self._grasp_targets(corrected_local), self._q(), use_waist=True,
                        free_normal_roll=False,
                        collision_obstacles=(Obstacle(
                            record.box.name, np.asarray(size), corrected_world),),
                        allowed_obstacle_links=ASSIST_TOUCH_LINKS,
                        minimum_joint_margins=ASSISTED_WRIST_JOINT_MARGINS,
                        stage=f'place_alignment_{attempt + 1}')
                    await self._stage(
                        handle, Place, f'align_{attempt + 1}', 0.72 + attempt * 0.02, q,
                        mode=mode, mass=record.box.mass, center=corrected_local.translation,
                        squeezing=True, attached_object=attached_object,
                        allowed_obstacle_links=ASSIST_TOUCH_LINKS)
            if mode == 'assisted' and not already_placed:
                self.detach_pub.publish(Empty())
                await self._wait(lambda: all(self.assist_state.get(link) == 'detached'
                                             for link in ASSIST_LINKS),
                                 'assisted wrist release', timeout=3.0)
                world_box = self._collision_object(record.box.name, size,
                                                   self._object_transform(self.box_pose))
                scene = PlanningScene()
                scene.is_diff = True
                scene.robot_state.is_diff = True
                attached = AttachedCollisionObject()
                attached.link_name = 'right_wrist_yaw_link'
                attached.object.id = record.box.name
                attached.object.operation = CollisionObject.REMOVE
                scene.robot_state.attached_collision_objects.append(attached)
                scene.world.collision_objects.append(world_box)
                request = ApplyPlanningScene.Request()
                request.scene = scene
                response = await self._service_call(self.scene_client, request)
                if not response.success:
                    raise RuntimeError('failed to detach the box in the MoveIt planning scene')
                self.assist_box_in_link = None
            elif mode == 'physics':
                # Physics-only placement removes hand contact gradually, then confirms the
                # released box settles inside the slot before reporting success.
                release_targets = palm_targets(
                    target_local, size, standoff=0.03,
                    contact_offset=self.place_contact_offset)
                q = self._ik(release_targets, q, use_waist=True, stage='place_release')
                await self._stage(handle, Place, 'release', 0.78, q, mode=mode,
                                  mass=0.0, center=None)
            q = await self._wait_for_stable_q()
            retreat_targets = self._retreat_targets(q, assisted=mode == 'assisted')
            q = self._ik(retreat_targets, q, use_waist=True, stage='place_retreat')
            await self._stage(handle, Place, 'retreat', 0.90, q, mode=mode,
                              mass=0.0, center=None)
            await self._verify_placed(target_pose, size)
            result.is_placed = True
            result.final_pose.header.frame_id = self.frame
            result.final_pose.pose = self.box_pose
            result = await self._finish(handle, success=True, result=result)
            return result
        except asyncio.CancelledError:
            result.failure_reason = 'canceled'
            return await self._finish(handle, success=False, result=result, failure='canceled')
        except Exception as error:  # noqa: BLE001
            self.get_logger().error(f'Place failed: {type(error).__name__}: {error}')
            return await self._finish(handle, success=False, result=result, failure=str(error))

    async def _verify_placed(self, expected, size, timeout=15.0):
        deadline = time.monotonic() + timeout
        previous = self.box_pose
        settled_since = None
        while rclpy.ok() and time.monotonic() < deadline:
            pose = self.box_pose
            if pose is not None and pose is not previous:
                previous = pose
                if self._pose_matches(pose, expected):
                    now = self.get_clock().now().nanoseconds
                    if settled_since is None:
                        settled_since = now
                    elif now - settled_since >= 250_000_000:
                        position, yaw, tilt = self._pose_errors(pose, expected)
                        self.get_logger().info(
                            f'P1_PLACED error_m={position} yaw_deg={yaw} tilt_deg={tilt}')
                        return
                else:
                    settled_since = None
            time.sleep(0.05)
        actual = self.box_pose
        if actual is None:
            raise RuntimeError('is_placed failed: ground-truth box pose disappeared')
        position, yaw, tilt = self._pose_errors(actual, expected)
        raise RuntimeError(
            f'is_placed failed: final position error {position:.3f} m, '
            f'yaw error {yaw:.1f} degrees, tilt {tilt:.1f} degrees')

    @staticmethod
    def _pose_errors(actual, expected):
        error = np.array([actual.position.x - expected.position.x,
                          actual.position.y - expected.position.y,
                          actual.position.z - expected.position.z])
        yaw_error = abs(_wrap(_yaw(actual.orientation) - _yaw(expected.orientation)))
        tilt = math.acos(np.clip(_quat_matrix(actual.orientation)[2, 2], -1., 1.))
        return np.linalg.norm(error), math.degrees(yaw_error), math.degrees(tilt)

    @classmethod
    def _pose_matches(cls, actual, expected):
        if actual is None:
            return False
        position, yaw, tilt = cls._pose_errors(actual, expected)
        return position <= 0.03 and yaw <= 5.0 and tilt <= 10.0

    async def _set_posture(self, handle):
        result = SetPosture.Result()
        try:
            named = robot_model.posture(handle.request.posture)
            await self._wait(lambda: self.joints is not None, 'joint states')
            await self._set_trajectory_active(True)
            await self._wait_for_stable_q()
            values = np.array([named.get(name, 0.0) for name in UPPER_BODY_JOINTS], float)
            await self._move_q(values, goal_handle=handle)
            result = await self._finish(handle, success=True, result=result)
            return result
        except asyncio.CancelledError:
            return await self._finish(handle, success=False, result=result, failure='canceled')
        except Exception as error:  # noqa: BLE001
            self.get_logger().error(f'SetPosture failed: {type(error).__name__}: {error}')
            return await self._finish(handle, success=False, result=result, failure=str(error))


def main():
    # Finish the current callback before SIGINT tears down the ROS context.
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGTERM)
    node = ManipulationServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        while rclpy.ok() and not stop.is_set():
            executor.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    except RuntimeError as error:
        if rclpy.ok():
            raise
        node.get_logger().debug(f'ignoring executor shutdown race: {error}')
    finally:
        executor.remove_node(node)
        executor.shutdown(timeout_sec=5.0, wait_for_threads=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
