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
MoveIt plans execute through the upper-body trajectory controller (issue #3).

The P1 cell (seed 49) runs with move_group; the test adds the cell's table and shelf to the
planning scene. OMPL moves both arms to each named state, and Pilz LIN moves each hand 5 cm
straight away from the box and back. During every execution, each of the 29 joints must have
exactly one claiming controller. The plans go to the controller unchanged, without the gravity
set-points of the P1 skill server, so the tip error records the PD sag under the arm's weight.
Evidence: $HL_EVIDENCE_DIR/moveit/execution.json.
"""

import json
import os
import pathlib
import sys
import time
import unittest
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from hl_gazebo import scenario as scenario_lib
from hl_manipulation import robot_model
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (CollisionObject, Constraints, JointConstraint,
                             OrientationConstraint, PlanningScene, PositionConstraint)
from moveit_msgs.srv import ApplyPlanningScene
import numpy as np
import pinocchio as pin
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
import yaml

sys.path.insert(0, os.path.dirname(__file__))
from sim_test_utils import actuators, evidence_dir, include_sim, SimClient  # noqa: E402, I100

SEED = 49
TRAJECTORY = 'upper_body_trajectory_controller'
FREEZE = ('arms_freeze_controller', 'waist_yaw_freeze_controller')
STATES = ('pre_grasp', 'carry', 'pre_place', 'home')
STROKE = 0.05
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


@pytest.mark.launch_test
def generate_test_description():
    move_group = pathlib.Path(get_package_share_directory('hl_moveit_config')) / 'launch' / \
        'move_group.launch.py'
    return LaunchDescription([
        include_sim(seed=SEED, camera=False, lidar=False),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(move_group))),
        launch_testing.actions.ReadyToTest(),
    ])


def named_arm_state(name):
    srdf = (pathlib.Path(get_package_share_directory('hl_moveit_config')) / 'config' /
            'g1.srdf').read_text()
    return {j.get('name'): float(j.get('value'))
            for entry in ET.fromstring(srdf).iter('group_state') if entry.get('name') == name
            for j in entry}


def box_object(name, size, transform):
    obj = CollisionObject(id=name, operation=CollisionObject.ADD)
    obj.header.frame_id = 'pelvis'
    obj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX,
                                         dimensions=[float(v) for v in size]))
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in transform.translation)
    x, y, z, w = pin.Quaternion(transform.rotation).coeffs()
    pose.orientation.x, pose.orientation.y = float(x), float(y)
    pose.orientation.z, pose.orientation.w = float(z), float(w)
    obj.primitive_poses.append(pose)
    return obj


class TestMoveItExecution(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = SimClient('moveit_execution_test')
        node = cls.client.node
        cls.move = ActionClient(node, MoveGroup, '/move_action')
        cls.scene_client = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
        cls.record = None
        node.create_subscription(String, '/hl/sim/scenario', cls._on_scenario, LATCHED)
        cls.report = {'seed': SEED, 'motions': []}

    @classmethod
    def tearDownClass(cls):
        (evidence_dir('moveit') / 'execution.json').write_text(
            json.dumps(cls.report, indent=2) + '\n')
        cls.client.destroy()
        rclpy.shutdown()

    @classmethod
    def _on_scenario(cls, msg):
        data = yaml.safe_load(msg.data)
        data['box'] = scenario_lib.Box(**data['box'])
        cls.record = scenario_lib.Scenario(**data)

    def owners(self):
        owners = {name: [] for name in actuators()}
        for name, controller in self.client.controllers().items():
            if controller.state == 'active':
                for joint in {i.split('/')[0] for i in controller.claimed_interfaces}:
                    owners.setdefault(joint, []).append(name)
        return owners

    def add_cell_to_scene(self):
        static, box = robot_model.scenario_obstacles(self.record)
        height = robot_model.pelvis_height()
        scene = PlanningScene(is_diff=True)
        for index, obstacle in enumerate(static + [box]):
            pose = obstacle.pose.copy()
            pose.translation[2] -= height
            scene.world.collision_objects.append(
                box_object(f'cell_{index}', obstacle.size, pose))
        response = self.client.call(self.scene_client, ApplyPlanningScene.Request(scene=scene))
        self.assertTrue(response.success)
        return len(scene.world.collision_objects)

    def execute(self, label, goal, timeout=120.0):
        """Send a MoveGroup goal and check joint ownership while it runs."""
        goal.planning_options.plan_only = False
        goal.request.start_state.is_diff = True
        sent = self.move.send_goal_async(goal)
        self.assertTrue(self.client.spin_until(sent.done, 30.0))
        result_future = sent.result().get_result_async()
        violations, polls = [], 0
        end = time.monotonic() + timeout
        while not result_future.done() and time.monotonic() < end:
            owners = self.owners()
            polls += 1
            violations += [(j, c) for j, c in owners.items() if len(c) != 1]
            self.client.spin_for(0.2)
        self.assertTrue(result_future.done(), f'{label}: no result')
        result = result_future.result().result
        trajectory = result.planned_trajectory.joint_trajectory
        entry = {'motion': label, 'error_code': result.error_code.val,
                 'points': len(trajectory.points), 'ownership_polls': polls,
                 'ownership_violations': violations}
        self.report['motions'].append(entry)
        self.assertEqual(result.error_code.val, 1, entry)
        self.assertGreater(polls, 0, entry)
        self.assertFalse(violations, entry)

    def named_goal(self, name):
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = 'both_arms'
        request.pipeline_id = 'ompl'
        request.planner_id = 'RRTConnectkConfigDefault'
        request.allowed_planning_time = 10.0
        request.num_planning_attempts = 3
        request.max_velocity_scaling_factor = 0.3
        request.max_acceleration_scaling_factor = 0.3
        constraints = Constraints(name=name)
        for joint, value in {**named_arm_state(name), 'waist_yaw_joint': 0.0}.items():
            constraints.joint_constraints.append(JointConstraint(
                joint_name=joint, position=value, tolerance_above=0.005,
                tolerance_below=0.005, weight=1.0))
        request.goal_constraints.append(constraints)
        return goal

    def lin_goal(self, side, distance):
        kinematics = robot_model.upper_body_kinematics()
        q = kinematics.vector(dict(zip(self.client.latest.name, self.client.latest.position)))
        normal = kinematics.palms(q)[side].rotation[:, 2]
        tip_name = f'{side}_wrist_yaw_link'
        tip = kinematics.frame(q, tip_name)
        target = tip.translation + distance * normal
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = f'{side}_arm'
        request.pipeline_id = 'pilz_industrial_motion_planner'
        request.planner_id = 'LIN'
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.2
        request.max_acceleration_scaling_factor = 0.2
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = (float(v) for v in target)
        x, y, z, w = pin.Quaternion(tip.rotation).coeffs()
        pose.orientation.x, pose.orientation.y = float(x), float(y)
        pose.orientation.z, pose.orientation.w = float(z), float(w)
        position = PositionConstraint(link_name=tip_name, weight=1.0)
        position.header.frame_id = 'pelvis'
        position.constraint_region.primitives.append(
            SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[1e-4]))
        position.constraint_region.primitive_poses.append(pose)
        orientation = OrientationConstraint(link_name=tip_name, weight=1.0,
                                            orientation=pose.orientation,
                                            absolute_x_axis_tolerance=0.01,
                                            absolute_y_axis_tolerance=0.01,
                                            absolute_z_axis_tolerance=0.01)
        orientation.header.frame_id = 'pelvis'
        request.goal_constraints.append(Constraints(position_constraints=[position],
                                                    orientation_constraints=[orientation]))
        return goal, target, tip_name

    def test_plans_execute_with_one_owner_per_joint(self):
        client = self.client
        self.assertTrue(self.move.wait_for_server(timeout_sec=300.0))
        client.wait_for_states({TRAJECTORY: 'inactive', **{n: 'active' for n in FREEZE}})
        self.assertTrue(client.spin_until(lambda: self.record is not None and
                                          client.latest is not None, 60.0))
        self.report['scene_objects'] = self.add_cell_to_scene()
        self.assertTrue(client.switch(activate=[TRAJECTORY], deactivate=FREEZE))
        try:
            for name in STATES[:1]:
                self.execute(f'ompl:{name}', self.named_goal(name))
            for side in ('left', 'right'):
                for distance in (-STROKE, STROKE):
                    goal, target, tip = self.lin_goal(side, distance)
                    self.execute(f'pilz_lin:{side}:{distance:+.2f}m', goal, timeout=60.0)
                    client.spin_for(1.0)
                    kinematics = robot_model.upper_body_kinematics()
                    q = kinematics.vector(dict(zip(client.latest.name, client.latest.position)))
                    reached = float(np.linalg.norm(kinematics.frame(q, tip).translation - target))
                    self.report['motions'][-1]['tip_error_m'] = round(reached, 4)
            for name in STATES[1:]:
                self.execute(f'ompl:{name}', self.named_goal(name))
        finally:
            client.spin_for(1.0)
            self.assertTrue(client.switch(activate=FREEZE, deactivate=[TRAJECTORY]))
        bad = {j: c for j, c in self.owners().items() if len(c) != 1}
        self.assertFalse(bad)
