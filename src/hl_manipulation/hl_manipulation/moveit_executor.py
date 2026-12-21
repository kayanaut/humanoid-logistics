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
"""MoveIt-backed execution of joint-space manipulation targets."""

import datetime
import json
import os
import pathlib
import time

from action_msgs.msg import GoalStatus
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (CollisionObject, Constraints, JointConstraint,
                             MoveItErrorCodes, PlanningScene,
                             PlanningSceneComponents)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.action import ActionClient
from rosidl_runtime_py.convert import message_to_ordereddict

from .deadline import Deadline
from .kinematics import UPPER_BODY_JOINTS

MOVE_TIMEOUT = 120.0  # s of simulation time, far above any planned move
CONNECT_ATTEMPTS = 5  # tries of the first move while move_group finds the controller
CONNECT_WAIT = 1.0    # s between them
UNMOVED = 0.005       # rad, largest joint change of a move that never started
# An E-stop deactivates the trajectory controller, which then aborts its goal. The controller
# reports that up to 50 ms later (action_monitor_rate), and never if a cancel arrives in between:
# move_group then waits forever. So a cancel waits for the E-stop message, and an E-stop's abort
# goes first. Both are wall time, like the controller's timer.
CANCEL_DELAY = 0.1    # s before a cancel goes to move_group
ABORT_GRACE = 0.5     # s the controller has to report its abort while the E-stop is engaged


class MovePlanError(RuntimeError):
    """Raised when MoveIt cannot plan or execute a manipulation target."""


class ControllerNotConnected(MovePlanError):
    """move_group refused its first move because it had not found the controller yet."""


class MoveItExecutor:
    """Plan and execute collision-checked upper-body joint targets through move_group."""

    def __init__(self, node, action_name='/move_action'):
        self.node = node
        self.client = ActionClient(node, MoveGroup, action_name)
        self.connected = False  # True once move_group has reached the trajectory controller
        self.capture_dir = os.environ.get('HL_MOVEIT_CAPTURE_DIR', '')
        self.captured_success = False
        self.captured_attached_success = False
        self.capture_index = 0

    async def _capture_scene(self):
        if not self.capture_dir:
            return None
        client = getattr(self.node, 'get_scene_client', None)
        if client is None or not client.service_is_ready():
            return None
        request = GetPlanningScene.Request()
        request.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_GEOMETRY |
            PlanningSceneComponents.ROBOT_STATE |
            PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS |
            PlanningSceneComponents.ALLOWED_COLLISION_MATRIX |
            PlanningSceneComponents.TRANSFORMS |
            PlanningSceneComponents.LINK_PADDING_AND_SCALING)
        try:
            return await client.call_async(request)
        except Exception as error:  # noqa: BLE001
            self.node.get_logger().warning(f'P1 replay capture could not read scene: {error}')
            return None

    async def _remove_attached_world_duplicates(self):
        get_client = getattr(self.node, 'get_scene_client', None)
        apply_client = getattr(self.node, 'scene_client', None)
        if (get_client is None or apply_client is None or
                not get_client.service_is_ready() or not apply_client.service_is_ready()):
            return []
        request = GetPlanningScene.Request()
        request.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_GEOMETRY |
            PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        current = await get_client.call_async(request)
        attached_ids = {
            item.object.id for item in current.scene.robot_state.attached_collision_objects}
        duplicates = sorted({item.id for item in current.scene.world.collision_objects
                             if item.id in attached_ids})
        if not duplicates:
            return []

        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        for object_id in duplicates:
            removal = CollisionObject()
            removal.id = object_id
            removal.operation = CollisionObject.REMOVE
            scene.world.collision_objects.append(removal)
        apply = ApplyPlanningScene.Request()
        apply.scene = scene
        response = await apply_client.call_async(apply)
        if not response.success:
            raise MovePlanError(
                f'MoveIt refused to remove duplicate attached world objects: {duplicates}')

        verify_request = GetPlanningScene.Request()
        verify_request.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        verified = await get_client.call_async(verify_request)
        remaining = {item.id for item in verified.scene.world.collision_objects}
        if remaining.intersection(duplicates):
            raise MovePlanError(
                f'MoveIt retained duplicate attached world objects: {duplicates}')
        self.node.get_logger().warning(
            f'P1 removed stale world collision object(s) also attached to the robot: '
            f'{duplicates}')
        return duplicates

    def _current_joint_state(self):
        positions = getattr(self.node, 'joints', None) or {}
        velocities = getattr(self.node, 'joint_velocities', None) or {}
        names = list(positions)
        return {
            'name': names,
            'position': [float(positions[name]) for name in names],
            'velocity': [float(velocities.get(name, 0.0)) for name in names],
        }

    def _save_case(self, goal, scene, start_joint_state, *, passed, result_code,
                   result_message=''):
        if not self.capture_dir or scene is None:
            return
        self.capture_index += 1
        kind = 'pass' if passed else 'failure'
        stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')
        filename = f'moveit_{kind}_{self.capture_index:03d}_{stamp}.json'
        path = pathlib.Path(self.capture_dir) / filename
        scene_message = scene.scene
        has_attached_object = bool(scene_message.robot_state.attached_collision_objects)
        payload = {
            'schema_version': 1,
            'case_type': 'moveit',
            'recorded_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
            'snapshot_id': os.environ.get('HL_P1_SNAPSHOT_ID', ''),
            'outcome': 'pass' if passed else 'failure',
            'result_code': int(result_code),
            'result_message': result_message,
            'request': message_to_ordereddict(goal.request),
            'planning_options': message_to_ordereddict(goal.planning_options),
            'planning_scene': message_to_ordereddict(scene_message),
            'start_joint_state': start_joint_state,
            'attached_box': [message_to_ordereddict(item) for item in
                             scene_message.robot_state.attached_collision_objects],
            'allowed_collision_matrix': message_to_ordereddict(
                scene_message.allowed_collision_matrix),
        }
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(payload, indent=2) + '\n')
        self.node.get_logger().info(f'P1 replay case saved: {path}')
        return has_attached_object

    async def move(self, positions, *, planning_time=4.0, velocity_scale=0.12,
                   canceled=lambda: False):
        """
        Plan and execute one full upper-body target; raise MovePlanError on failure.

        move_group may need seconds to discover the trajectory controller. It aborts a move that
        comes earlier, before the arms start, so the first move is repeated until it connects.
        A move ends early once `canceled` returns True.
        """
        for attempt in range(1, CONNECT_ATTEMPTS + 1):
            try:
                result = await self._move_once(
                    positions, planning_time, velocity_scale, canceled)
            except ControllerNotConnected as error:
                if attempt == CONNECT_ATTEMPTS or canceled() or self.node.estop_engaged:
                    raise
                self.node.get_logger().warning(f'{error}; trying again in {CONNECT_WAIT:.0f} s')
                time.sleep(CONNECT_WAIT)
            else:
                self.connected = True
                return result

    def _unmoved(self, before):
        """Return True when no upper-body joint has moved since `before`."""
        now = getattr(self.node, 'joints', None) or {}
        return bool(before) and all(
            abs(now.get(name, float('inf')) - before.get(name, 0.0)) <= UNMOVED
            for name in UPPER_BODY_JOINTS)

    async def _move_once(self, positions, planning_time, velocity_scale, canceled):
        deadline = time.monotonic() + 30.0
        while not self.client.server_is_ready():
            if time.monotonic() >= deadline:
                raise MovePlanError('move_group action is unavailable')
            time.sleep(0.05)

        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = 'both_arms'
        request.pipeline_id = 'ompl'
        request.planner_id = 'RRTConnectkConfigDefault'
        request.num_planning_attempts = 3
        request.allowed_planning_time = planning_time
        request.max_velocity_scaling_factor = velocity_scale
        request.max_acceleration_scaling_factor = velocity_scale
        constraints = Constraints()
        for joint, position in zip(UPPER_BODY_JOINTS, positions):
            constraint = JointConstraint()
            constraint.joint_name = joint
            constraint.position = float(position)
            constraint.tolerance_above = 0.005
            constraint.tolerance_below = 0.005
            constraint.weight = 1.0
            constraints.joint_constraints.append(constraint)
        request.goal_constraints.append(constraints)
        goal.planning_options.plan_only = False
        goal.planning_options.replan = False

        await self._remove_attached_world_duplicates()

        capture_scene = None
        should_capture = self.capture_dir and (
            not self.captured_success or not self.captured_attached_success)
        start_joint_state = self._current_joint_state() if self.capture_dir else {}
        if should_capture:
            capture_scene = await self._capture_scene()
        joints_before = dict(getattr(self.node, 'joints', None) or {})
        action_started = time.monotonic()
        monitor_started = None
        last_state = None

        def feedback_callback(message):
            nonlocal monitor_started, last_state
            state = message.feedback.state
            if state != last_state:
                self.node.get_logger().info(f'P1_MOVEIT_STATE state={state}')
                last_state = state
            if state == 'MONITOR' and monitor_started is None:
                monitor_started = time.monotonic()

        sent = await self.client.send_goal_async(goal, feedback_callback=feedback_callback)
        if not sent.accepted:
            if self.capture_dir and capture_scene is None:
                capture_scene = await self._capture_scene()
            if capture_scene is not None:
                self._save_case(goal, capture_scene, start_joint_state, passed=False,
                                result_code=MoveItErrorCodes.FAILURE,
                                result_message='move_group rejected the joint target')
            raise MovePlanError('move_group rejected the joint target')
        result = self._wait_for_result(sent, lambda: monitor_started is not None, canceled)
        code = result.result.error_code.val
        action_finished = time.monotonic()
        if monitor_started is not None:
            planning_elapsed = monitor_started - action_started
            execution_elapsed = action_finished - monitor_started
        else:
            planning_elapsed = result.result.planning_time or action_finished - action_started
            execution_elapsed = 0.0
        self.node.get_logger().info(
            f'P1_TIMING stage=planning elapsed_s={planning_elapsed:.3f} '
            f'outcome={"success" if code == MoveItErrorCodes.SUCCESS else "failure"}')
        if execution_elapsed > 0.0:
            self.node.get_logger().info(
                f'P1_TIMING stage=execution elapsed_s={execution_elapsed:.3f} '
                f'outcome={"success" if code == MoveItErrorCodes.SUCCESS else "failure"}')
        passed = result.status == GoalStatus.STATUS_SUCCEEDED and \
            code == MoveItErrorCodes.SUCCESS
        if not passed and capture_scene is None:
            capture_scene = await self._capture_scene()
        scene_has_attached = False
        should_save_pass = (not self.captured_success or
                            (capture_scene is not None and
                             bool(capture_scene.scene.robot_state.attached_collision_objects)
                             and not self.captured_attached_success))
        if capture_scene is not None and (not passed or should_save_pass):
            scene_has_attached = self._save_case(
                goal, capture_scene, start_joint_state, passed=passed,
                result_code=code, result_message=result.result.error_code.message)
            if passed:
                self.captured_success = True
                self.captured_attached_success |= scene_has_attached
        if result.status == GoalStatus.STATUS_CANCELED:
            raise MovePlanError('move_group motion was canceled')
        if result.status != GoalStatus.STATUS_SUCCEEDED or code != MoveItErrorCodes.SUCCESS:
            # Feedback reaches MONITOR only after planning succeeded and the arms started.
            stage = 'planning' if monitor_started is None else 'execution'
            message = f'move_group {stage} failed: status {result.status}, error code {code}'
            if (code == MoveItErrorCodes.CONTROL_FAILED and not self.connected and
                    self._unmoved(joints_before)):
                raise ControllerNotConnected(message)
            raise MovePlanError(message)
        return result.result

    def _wait_for_result(self, sent, executing, canceled):
        """Return the action result; cancel the goal on request or when it never ends."""
        future = sent.get_result_async()
        deadline = Deadline(self.node.get_clock(), MOVE_TIMEOUT)
        requested = None  # wall time of the cancel request; infinite once it was sent
        while not future.done():
            if requested is None and canceled():
                requested = time.monotonic()
            if requested is not None:
                delay = ABORT_GRACE if self.node.estop_engaged else CANCEL_DELAY
                if time.monotonic() - requested >= delay:
                    sent.cancel_goal_async()
                    requested = float('inf')
            if deadline.expired():
                sent.cancel_goal_async()
                stage = 'execution' if executing() else 'planning'
                raise MovePlanError(f'move_group {stage} failed: no result, '
                                    f'{deadline.describe()}')
            time.sleep(0.01)
        return future.result()
