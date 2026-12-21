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
"""Arm motion of the skill server: controller ownership, IK with replay capture, MoveIt moves."""

import asyncio
import datetime
import json
import os
import pathlib
import time

from controller_manager_msgs.srv import ListControllers, SwitchController
import numpy as np
import rclpy

from . import robot_model
from .deadline import Deadline
from .ik_planner import IKPlanningError
from .kinematics import UPPER_BODY_JOINTS
from .moveit_executor import MoveItExecutor, MovePlanError
from .waiting import call_service, wait_for

TRAJECTORY = 'upper_body_trajectory_controller'
FREEZE = ['arms_freeze_controller', 'waist_yaw_freeze_controller']
SETTLED_JOINT_VELOCITY = 0.02  # rad/s, avoids planning while a loaded arm is still sagging
VELOCITY_SCALE = {'assisted': 0.55, 'physics': 0.08}


class ArmMotion:
    """Moves the upper body to joint targets and hands it back to the freeze controllers."""

    def __init__(self, node, planner, *, ik_seed, stage_seeds):
        self.node = node
        self.planner = planner
        self.ik_seed = ik_seed
        self.stage_seeds = stage_seeds
        self.moveit = MoveItExecutor(node)
        self.ik_capture_index = 0
        self.list_client = node.create_client(
            ListControllers, '/controller_manager/list_controllers',
            callback_group=node.callbacks)
        self.switch_client = node.create_client(
            SwitchController, '/controller_manager/switch_controller',
            callback_group=node.callbacks)

    def log(self, message):
        self.node.get_logger().info(message)

    # -- controller ownership --------------------------------------------------------------
    def acquire_arms(self, active=True):
        """Hand the upper body to the trajectory controller, or back to the freeze ones."""
        if not self.list_client.service_is_ready():
            wait_for(self.list_client.service_is_ready,
                     'controller_manager list service', timeout=120.0)
        # Controller spawners are launched together with the mission stack. The mission action
        # can become visible before the inactive trajectory controller has finished loading.
        # Wait for it by name before attempting the strict ownership handoff.
        deadline = time.monotonic() + 120.0
        states = None
        while time.monotonic() < deadline:
            states = call_service(self.list_client, ListControllers.Request())
            if any(item.name == TRAJECTORY for item in states.controller):
                break
            time.sleep(0.1)
        else:
            raise TimeoutError(f'{TRAJECTORY} did not finish loading')
        current = {item.name: item.state for item in states.controller}
        if active == (current.get(TRAJECTORY) == 'active'):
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
        response = call_service(self.switch_client, request)
        if not response.ok:
            detail = getattr(response, 'error_string', '')
            raise RuntimeError('controller_manager refused the upper-body controller switch' +
                               (f': {detail}' if detail else ''))

    def release_arms(self):
        """Hand the upper body back to the freeze controllers."""
        self.acquire_arms(False)

    # -- measured joints -------------------------------------------------------------------
    def positions(self):
        """Return the measured upper-body joint positions."""
        if self.node.joints is None:
            raise RuntimeError('joint states are not available')
        return np.array([self.node.joints[name] for name in UPPER_BODY_JOINTS], float)

    def settled_positions(self, *, timeout=8.0, tolerance=0.002,
                          velocity_tolerance=SETTLED_JOINT_VELOCITY, samples=8):
        """Return a fresh joint vector after position and velocity settle."""
        node = self.node
        deadline = Deadline(node.get_clock(), timeout)
        previous = None
        previous_version = -1
        stable_samples = 0
        while rclpy.ok() and not deadline.expired():
            version = node.joint_state_version
            if node.joints is not None and version != previous_version:
                current = self.positions()
                velocities = np.asarray([
                    node.joint_velocities.get(name, float('inf'))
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

    # -- inverse kinematics ----------------------------------------------------------------
    def ik(self, targets, q0, *, use_waist=False, free_normal_roll=False,
           max_reseeds=180, preferred_clearance=0.005, collision_obstacles=(),
           allowed_obstacle_links=(), minimum_joint_margins=None, stage='ik'):
        """Return a collision-clear joint target; save the inputs when a replay would help."""
        started = time.monotonic()
        stage_seed = self.stage_seeds.get(stage, -1)
        ik_seed = stage_seed if stage_seed >= 0 else self.ik_seed
        q0 = np.asarray(q0, float)
        nominal = self.planner.kin.vector(robot_model.posture('home'), q0)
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
                [sorted(pair) for pair in self.planner.disabled_collisions]),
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
            result = self.planner.solve(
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
            self.log(f'P1_TIMING stage=ik elapsed_s={elapsed:.3f} outcome=failure '
                     f'stage_name={stage}')
            raise MovePlanError(str(error)) from error
        elapsed = time.monotonic() - started
        if pending_path is not None:
            if elapsed >= 2.0:
                case['ik_succeeded_before_clearance'] = True
                case['best_q'] = np.asarray(result, float).tolist()
                case.update(stats)
                self._save_ik_replay_case(case, '', outcome='pass')
            pending_path.unlink(missing_ok=True)
        self.log(f'P1_TIMING stage=ik elapsed_s={elapsed:.3f} outcome=success '
                 f'stage_name={stage}')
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
        self.log(f'P1 replay case saved: {path} outcome={outcome}')
        return path

    # -- moves -----------------------------------------------------------------------------
    async def move(self, q, *, mode='physics', mass=0.0, center=None, squeezing=False,
                   goal_handle=None, attached_object=None, allowed_obstacle_links=()):
        """Plan and execute one move, then wait until the arms have settled."""
        q = np.asarray(q, float)
        if goal_handle and goal_handle.is_cancel_requested:
            raise asyncio.CancelledError()
        if self.node.estop_engaged:
            raise RuntimeError('E-stop is engaged')
        refs = self.planner.references(
            q, mode=mode, mass=mass, center=center, squeezing=squeezing,
            attached_object=attached_object, allowed_obstacle_links=allowed_obstacle_links)

        def box_position(positions):
            pose = self.planner.attached_pose(positions, attached_object)
            return np.round(pose.translation, 3).tolist()

        if attached_object is not None:
            self.log(f'attached box in the pelvis frame before execution: '
                     f'target={box_position(q)} m, reference={box_position(refs)} m')
        result = await self.moveit.move(
            refs, planning_time=5.0, velocity_scale=VELOCITY_SCALE[mode],
            canceled=lambda: bool(goal_handle and goal_handle.is_cancel_requested))
        if result.error_code.val != 1:
            raise MovePlanError(f'MoveIt execution failed: {result.error_code.val}')
        actual_q = self.settled_positions()
        if attached_object is not None:
            self.log(f'attached box in the pelvis frame after execution: '
                     f'{box_position(actual_q)} m')

    async def stage(self, handle, action_type, stage, progress, q, **options):
        """Report a skill stage as action feedback and execute its move."""
        self.feedback(handle, action_type, stage, progress, f'planning and executing {stage}')
        await self.move(q, goal_handle=handle, **options)

    @staticmethod
    def feedback(handle, action_type, stage, progress, message):
        feedback = action_type.Feedback()
        feedback.stage = stage
        feedback.progress = float(progress)
        feedback.message = message
        handle.publish_feedback(feedback)
