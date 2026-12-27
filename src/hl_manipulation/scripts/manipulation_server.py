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
"""
Action server of the two-handed skills: Pick, Place and SetPosture.

This node holds the measured state (joints, box, scenario, base pose, E-stop) and runs one skill
at a time. The skills live in hl_manipulation.pick and hl_manipulation.place; they share the arm
motion (motion), the MoveIt scene (scene), the checks (verification) and the ROS-free planner
(grasp_planner).
"""

import asyncio
from dataclasses import replace
from functools import partial
import pathlib
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from hl_common.node_main import run
from hl_gazebo import scenario as scenario_lib
from hl_manipulation import robot_model
from hl_manipulation.contact import PHYSICS_GRASP
from hl_manipulation.geometry import (as_seen_by_robot, fill_pose, pose_se3, transform_se3,
                                      yaw)
from hl_manipulation.grasp_planner import GraspPlanError, GraspPlanner
from hl_manipulation.grip_monitor import GripMonitor, palm_gap
from hl_manipulation.kinematics import UPPER_BODY_JOINTS
from hl_manipulation.motion import ArmMotion
from hl_manipulation.moveit_executor import MovePlanError
from hl_manipulation.pick import PickSkill
from hl_manipulation.place import PlaceSkill
from hl_manipulation.scene import PlanningSceneClient
from hl_manipulation.waiting import wait_for
from hl_msgs.action import Pick, Place, SetPosture
import numpy as np
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

GRASP_MODES = ('physics', 'assisted')
AT_HOME = 0.1            # rad, largest joint error of arms that count as being at home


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
        self.declare_parameter('carry_x_m', 0.0)     # 0: keep the box where the lift left it
        self.declare_parameter('mission_frame', 'map')
        self.declare_parameter('gain_overrides', '')
        self.settings = {name: parameter.value for name, parameter in
                         self.get_parameters_by_prefix('').items()}
        if self.settings['default_grasp_mode'] not in GRASP_MODES:
            raise ValueError('default_grasp_mode must be physics or assisted')
        seeds = [self.settings[name] for name in (
            'ik_seed', 'ik_seed_pick_lift', 'ik_seed_place_carry')]
        if seeds[0] < 0 or min(seeds[1:]) < -1:
            raise ValueError('IK seeds must be nonnegative; -1 selects the default seed')
        self.frame = self.settings['mission_frame']

        # Measured state; the skills read it and the callbacks below write it.
        self.joints = None
        self.joint_velocities = {}
        self.joint_state_version = 0
        self.scenario = None
        self.box_pose = None
        self.true_base = None   # pelvis pose from the simulator; only a walking robot has one
        self.assist_state = {}
        self.estop_engaged = False
        # The grasp that Pick measured and Place needs.
        self.box_in_palm = None
        self.attached_box = None
        self.grip = None         # watches a physics grasp; the assist reports its own state
        self.arms = None
        self._busy = False

        self.callbacks = ReentrantCallbackGroup()
        # Its own kinematics: the joint callback runs beside the skills, which use the planner's.
        self.grip_kin = robot_model.upper_body_kinematics()
        joint_callbacks = MutuallyExclusiveCallbackGroup()
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.planner = GraspPlanner(
            robot_model.upper_body_kinematics(), robot_model.robot_collision(),
            self._disabled_self_collisions(), self._stiffness(),
            squeeze_force_n=self.settings['squeeze_force_n'],
            warn=lambda message: self.get_logger().warning(message))
        self.motion = ArmMotion(self, self.planner, ik_seed=seeds[0], stage_seeds={
            'pick_lift': seeds[1], 'place_carry': seeds[2]})
        self.scene = PlanningSceneClient(self)
        # moveit_executor.py reads the planning scene through these two names.
        self.scene_client = self.scene.apply_client
        self.get_scene_client = self.scene.get_client

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10,
                                 callback_group=joint_callbacks)
        for message, topic, callback, qos in (
                (String, '/hl/sim/scenario', self._on_scenario, latched),
                (TFMessage, '/hl/sim/ground_truth/poses', self._on_poses, 10),
                (TFMessage, '/hl/sim/ground_truth/robot_pose', self._on_robot_pose, 10),
                (String, '/hl/grasp_assist/state', self._on_assist, latched),
                (Bool, '/hl/safety/estop', self._on_estop, latched)):
            self.create_subscription(message, topic, callback, qos,
                                     callback_group=self.callbacks)
        self.arms_pub = self.create_publisher(String, '/hl/manipulation/arms', latched)
        self.attach_pub = self.create_publisher(Empty, '/hl/grasp_assist/attach', 10)
        self.detach_pub = self.create_publisher(Empty, '/hl/grasp_assist/detach', 10)

        pick, place = PickSkill(self), PlaceSkill(self)
        self._servers = [
            ActionServer(self, action, name, callback, goal_callback=self._goal,
                         cancel_callback=self._cancel, callback_group=self.callbacks)
            for action, name, callback in (
                # rclpy awaits only callbacks that it recognises as coroutines: a partial is one,
                # a lambda that returns a coroutine is not.
                (Pick, '/hl/manipulation/pick', partial(self._run_skill, pick)),
                (Place, '/hl/manipulation/place', partial(self._run_skill, place)),
                (SetPosture, '/hl/manipulation/set_posture', self._set_posture))]
        self.get_logger().info('Manipulation actions ready; default grasp mode='
                               f"{self.settings['default_grasp_mode']}")

    @staticmethod
    def _disabled_self_collisions():
        srdf = ET.parse(get_package_share_directory('hl_moveit_config') + '/config/g1.srdf')
        return {frozenset((item.get('link1'), item.get('link2')))
                for item in srdf.getroot().findall('disable_collisions')}

    def _stiffness(self):
        kp = robot_model.default_kp(UPPER_BODY_JOINTS)
        if self.settings['gain_overrides']:
            overrides = yaml.safe_load(
                pathlib.Path(self.settings['gain_overrides']).read_text())['joints']
            for index, name in enumerate(UPPER_BODY_JOINTS):
                if name in overrides:
                    kp[index] = float(overrides[name]['kp'])
        return kp

    # -- measured state --------------------------------------------------------------------
    def _on_joints(self, msg):
        self.joints = dict(zip(msg.name, msg.position))
        self.joint_velocities = dict(zip(msg.name, msg.velocity))
        self.joint_state_version += 1
        if self.arms is None:
            self.report_arms()
        grip = self.grip
        if grip is not None:
            stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
            if grip.lost(palm_gap(self.grip_kin, self.joints), stamp):
                self.get_logger().warning('the palms closed: the box left the hands')
                self.let_box_go()

    def _on_scenario(self, msg):
        self.scenario = scenario_lib.from_dict(yaml.safe_load(msg.data))

    def _on_robot_pose(self, msg):
        for transform in msg.transforms:
            if transform.child_frame_id == 'g1':
                self.true_base = transform_se3(transform.transform)

    def _on_poses(self, msg):
        box_name = self.scenario.box.name if self.scenario else 'box'
        for transform in msg.transforms:
            if transform.child_frame_id == box_name:
                box = transform_se3(transform.transform)
                if self.true_base is not None:
                    box = self._as_seen(box)
                if box is not None:
                    pose = Pose()
                    fill_pose(pose, box)
                    self.box_pose = pose

    def _as_seen(self, box):
        """Return the true box pose in the robot's map, or None while the robot has no pose."""
        try:
            believed = self.tf_buffer.lookup_transform(self.frame, 'pelvis', Time())
        except TransformException:
            return None
        return as_seen_by_robot(transform_se3(believed.transform), self.true_base, box)

    def _on_assist(self, msg):
        if ':' in msg.data:
            link, state = msg.data.split(':', 1)
            self.assist_state[link] = state
            self.report_arms()

    def _on_estop(self, msg):
        self.estop_engaged = bool(msg.data)

    def hold_box(self):
        """Start to watch a physics grasp: the palms hold the box now."""
        self.grip = GripMonitor(palm_gap(self.planner.kin, self.joints))
        self.report_arms()

    def let_box_go(self):
        self.grip = None
        self.report_arms()

    def report_arms(self):
        """Tell Nav2 and the velocity gate what the robot carries and how far it reaches."""
        if self.joints is None:
            return
        home = robot_model.posture('home')
        if self.grip is not None or 'attached' in self.assist_state.values():
            arms = 'holding'
        elif not self._busy and all(abs(self.joints[name] - home.get(name, 0.0)) < AT_HOME
                                    for name in UPPER_BODY_JOINTS):
            arms = 'home'
        else:
            arms = 'reaching'
        if arms != self.arms:
            self.arms = arms
            self.arms_pub.publish(String(data=arms))

    def base_pose(self):
        """Return the measured pose of the pelvis in the mission frame."""
        wait_for(lambda: self.tf_buffer.can_transform(self.frame, 'pelvis', Time()),
                 f'the transform {self.frame} -> pelvis')
        try:
            transform = self.tf_buffer.lookup_transform(self.frame, 'pelvis', Time())
        except TransformException as error:
            raise RuntimeError(f'the base pose is unknown: {error}') from error
        return transform_se3(transform.transform)

    def record_with_box_at(self, pose):
        """Return the scene with the box at a measured pose instead of its first one."""
        point = pose.position
        box = replace(self.scenario.box, pose=[point.x, point.y, point.z, yaw(pose.orientation)])
        return replace(self.scenario, box=box)

    def forget_lost_box(self):
        """Take a box that left the hands off the robot in MoveIt's scene."""
        if self.attached_box is None or 'attached' in self.assist_state.values():
            return
        name, size, _, _ = self.attached_box
        self.scene.release_box(name, size, self.base_pose().inverse() * pose_se3(self.box_pose))
        self.attached_box = None

    # -- goals -----------------------------------------------------------------------------
    def goal_pose(self, pose_stamped, allow_default=False):
        """Return the pose of a goal; an empty Pick goal means the box where it stands."""
        if pose_stamped.header.frame_id not in ('', self.frame):
            raise ValueError(f'expected object pose in {self.frame}, got '
                             f'{pose_stamped.header.frame_id}')
        point = pose_stamped.pose.position
        if (allow_default and not pose_stamped.header.frame_id and
                point.x == point.y == point.z == 0.0):
            return self.box_pose
        return pose_stamped.pose

    @staticmethod
    def box_size(vector, default):
        """Return the box size of a goal [m], or the default when the goal leaves it empty."""
        size = np.array([vector.x, vector.y, vector.z], float)
        if np.any(size <= 0.0):
            size = np.asarray(default, float)
        if np.any(size <= 0.0):
            raise ValueError('box size must be positive')
        return size

    def _goal(self, _request):
        if self._busy or self.estop_engaged:
            return GoalResponse.REJECT
        self._busy = True
        self.report_arms()
        return GoalResponse.ACCEPT

    def _cancel(self, _goal_handle):
        # The running skill sees the request: moveit_executor.py ends its move.
        return CancelResponse.ACCEPT

    def _finish(self, goal_handle, result, failure=None):
        result.success = failure is None
        result.failure_reason = str(failure or '')
        try:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            elif result.success:
                goal_handle.succeed()
            else:
                goal_handle.abort()
        finally:
            try:
                self.motion.release_arms()
            except Exception as error:  # noqa: BLE001
                self.get_logger().error(f'failed to return arms to freeze control: {error}')
            self._busy = False
            self.report_arms()
        return result

    async def _run_skill(self, skill, handle):
        """Run a skill; every failure becomes a defined result."""
        result = skill.action.Result()
        result.grasp_mode = handle.request.grasp_mode or self.settings['default_grasp_mode']
        try:
            if result.grasp_mode not in GRASP_MODES:
                raise ValueError('grasp_mode must be physics or assisted')
            self.forget_lost_box()
            await skill.run(handle, result)
        except asyncio.CancelledError:
            return self._finish(handle, result, 'canceled')
        except Exception as error:  # noqa: BLE001
            self.get_logger().error(
                f'{skill.action.__name__} failed: {type(error).__name__}: {error}')
            if isinstance(error, (GraspPlanError, MovePlanError)):
                result.failure_code = 'PLAN'
            return self._finish(handle, result, error)
        return self._finish(handle, result)

    async def _set_posture(self, handle):
        result = SetPosture.Result()
        try:
            named = robot_model.posture(handle.request.posture)
            wait_for(lambda: self.joints is not None, 'joint states')
            if self.arms == 'holding':
                raise RuntimeError('the robot holds a box')
            self.forget_lost_box()
            if self.scenario is not None and self.box_pose is not None:
                self.scene.apply(self.record_with_box_at(self.box_pose), self.base_pose())
            self.motion.acquire_arms()
            self.motion.settled_positions()
            values = np.array([named.get(name, 0.0) for name in UPPER_BODY_JOINTS], float)
            # The speed of the assisted grasp: the slow physics grasp only protects a held box.
            await self.motion.move(values, mode='assisted', goal_handle=handle)
        except asyncio.CancelledError:
            return self._finish(handle, result, 'canceled')
        except Exception as error:  # noqa: BLE001
            self.get_logger().error(f'SetPosture failed: {type(error).__name__}: {error}')
            return self._finish(handle, result, error)
        return self._finish(handle, result)


if __name__ == '__main__':
    run(ManipulationServer, threads=4)
