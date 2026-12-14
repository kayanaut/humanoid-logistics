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
Pilz LIN plans the straight squeeze motion of each arm (issue #3), without Gazebo.

move_group runs on the saved robot model (replay_move_group.launch.py). From the 'pre_grasp'
named state, each hand moves 5 cm along its palm normal, towards the box. The test checks that
Pilz plans it and that the hand stays on the straight line. MoveIt cannot plan two tips in one
Pilz request, so the P1 skill server reaches the same contact poses with IK targets instead.
Evidence: $HL_EVIDENCE_DIR/moveit/pilz_squeeze.json (or ./evidence).
"""

import json
import os
import pathlib
import time
import unittest
import xml.etree.ElementTree as ET

from geometry_msgs.msg import Pose
from hl_manipulation.kinematics import UPPER_BODY_JOINTS
from hl_manipulation.robot_model import posture, upper_body_kinematics
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, OrientationConstraint, PositionConstraint
import numpy as np
import pinocchio as pin
import pytest
import rclpy
from rclpy.action import ActionClient
from shape_msgs.msg import SolidPrimitive

STROKE = 0.05          # m along the palm normal
LINE_TOLERANCE = 1e-3  # m, largest distance of the hand from the straight line
END_TOLERANCE = 2e-3   # m, final hand position against the goal
TIP = '{side}_wrist_yaw_link'


@pytest.mark.launch_test
def generate_test_description():
    from ament_index_python.packages import get_package_share_directory
    launch = (pathlib.Path(get_package_share_directory('hl_moveit_config')) / 'launch' /
              'replay_move_group.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch))),
        launch_testing.actions.ReadyToTest(),
    ])


def named_state(name):
    from ament_index_python.packages import get_package_share_directory
    srdf = (pathlib.Path(get_package_share_directory('hl_moveit_config')) / 'config' /
            'g1.srdf').read_text()
    positions = dict(posture('home'))
    for entry in ET.fromstring(srdf).iter('group_state'):
        if entry.get('name') == name:
            positions.update({j.get('name'): float(j.get('value')) for j in entry})
    return positions


def lin_request(side, positions, kinematics):
    """Return the Pilz LIN goal that moves the arm's tip link STROKE along the palm normal."""
    q = kinematics.vector(positions)
    normal = kinematics.palms(q)[side].rotation[:, 2]
    tip = kinematics.frame(q, TIP.format(side=side))
    target = tip.translation + STROKE * normal
    goal = MoveGroup.Goal()
    request = goal.request
    request.group_name = f'{side}_arm'
    request.pipeline_id = 'pilz_industrial_motion_planner'
    request.planner_id = 'LIN'
    request.allowed_planning_time = 5.0
    request.max_velocity_scaling_factor = 0.2
    request.max_acceleration_scaling_factor = 0.2
    request.start_state.joint_state.name = list(positions)
    request.start_state.joint_state.position = [float(v) for v in positions.values()]
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in target)
    x, y, z, w = pin.Quaternion(tip.rotation).coeffs()
    pose.orientation.x, pose.orientation.y = float(x), float(y)
    pose.orientation.z, pose.orientation.w = float(z), float(w)
    region = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[1e-4])
    position = PositionConstraint(link_name=TIP.format(side=side), weight=1.0)
    position.header.frame_id = 'pelvis'
    position.constraint_region.primitives.append(region)
    position.constraint_region.primitive_poses.append(pose)
    orientation = OrientationConstraint(link_name=TIP.format(side=side), weight=1.0,
                                        orientation=pose.orientation,
                                        absolute_x_axis_tolerance=0.01,
                                        absolute_y_axis_tolerance=0.01,
                                        absolute_z_axis_tolerance=0.01)
    orientation.header.frame_id = 'pelvis'
    request.goal_constraints.append(Constraints(position_constraints=[position],
                                                orientation_constraints=[orientation]))
    goal.planning_options.plan_only = True
    return goal, tip.translation, target


class TestPilzSqueeze(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('pilz_squeeze_test')
        cls.client = ActionClient(cls.node, MoveGroup, '/move_action')
        cls.kinematics = upper_body_kinematics()
        cls.report = {}

    @classmethod
    def tearDownClass(cls):
        base = pathlib.Path(os.environ.get('HL_EVIDENCE_DIR', pathlib.Path.cwd() / 'evidence'))
        (base / 'moveit').mkdir(parents=True, exist_ok=True)
        (base / 'moveit' / 'pilz_squeeze.json').write_text(json.dumps(cls.report, indent=2))
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_until(self, future, timeout):
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return future.done()

    def plan(self, side):
        self.assertTrue(self.client.wait_for_server(timeout_sec=120.0))
        positions = named_state('pre_grasp')
        goal, start, target = lin_request(side, positions, self.kinematics)
        sent = self.client.send_goal_async(goal)
        self.assertTrue(self.spin_until(sent, 30.0))
        result_future = sent.result().get_result_async()
        self.assertTrue(self.spin_until(result_future, 60.0))
        result = result_future.result().result
        self.assertEqual(result.error_code.val, 1, f'{side}: Pilz LIN failed')
        trajectory = result.planned_trajectory.joint_trajectory
        direction = (target - start) / np.linalg.norm(target - start)
        q_start = self.kinematics.vector(positions)
        offsets, along = [], []
        for point in trajectory.points:
            values = dict(zip(trajectory.joint_names, point.positions))
            q = q_start.copy()
            for index, name in enumerate(UPPER_BODY_JOINTS):
                if name in values:
                    q[index] = values[name]
            hand = self.kinematics.frame(q, TIP.format(side=side)).translation - start
            along.append(float(hand @ direction))
            offsets.append(float(np.linalg.norm(hand - (hand @ direction) * direction)))
        final = self.kinematics.frame(q, TIP.format(side=side)).translation
        self.report[side] = {
            'points': len(trajectory.points),
            'duration_s': trajectory.points[-1].time_from_start.sec
            + trajectory.points[-1].time_from_start.nanosec * 1e-9,
            'stroke_m': STROKE, 'max_line_deviation_m': max(offsets),
            'final_error_m': float(np.linalg.norm(final - target)),
            'progress_monotonic': all(b >= a - 1e-6 for a, b in zip(along, along[1:])),
        }
        self.assertLess(max(offsets), LINE_TOLERANCE, self.report[side])
        self.assertLess(self.report[side]['final_error_m'], END_TOLERANCE, self.report[side])
        self.assertTrue(self.report[side]['progress_monotonic'])

    def test_left_squeeze_is_straight(self):
        self.plan('left')

    def test_right_squeeze_is_straight(self):
        self.plan('right')
