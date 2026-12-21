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
The planar base in the running simulation (issue #21, architecture §6.3 and §8).

The P2 stack runs the delivery of seed 0 with the assisted grasp and ground-truth box poses.

* test_1: every joint, the three virtual ones included, has exactly one owner. The base keeps its
  speed limits under commands far above them, and it stops by itself when the commands end.
  The operator's commands pass the velocity gate.
* test_2: an operator E-stop while the robot walks to the table. The base stops within its
  braking distance and then ignores /cmd_vel. The mission pauses, and a new one is refused. After
  a reset the operator can drive the base, the mission still waits, and a cancel ends it.
* test_3: the same stop while the robot walks with the box: the box stays in the hands. After a
  reset and a resume the robot delivers it.
Evidence: $HL_EVIDENCE_DIR/safety/planar_base.json.
"""

import json
import math
import os
import sys
import unittest

from geometry_msgs.msg import TwistStamped
from hl_msgs.action import ExecuteMission
from hl_msgs.msg import MissionStatus
from hl_msgs.srv import SetEStop
from launch import LaunchDescription
import launch_testing.actions
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
import yaml

sys.path.insert(0, os.path.dirname(__file__))
from sim_test_utils import (  # noqa: E402, I100
    activation_sets, actuators, evidence_dir, include_sim, share, SimClient)

SEED = 0
AXES = ('x', 'y', 'yaw')
SPEED_MARGIN = 1.05       # of the limit: the measured speed ripples around the commanded one
WALKING = 0.22            # m/s: Nav2 walks at about 0.3 m/s, slower with a box
STOPPED = 0.01            # m/s, the limit of the supervisor for a reset
STOP_LATENCY = 0.15       # s of simulation time from the request to the first braking cycle
STANDSTILL_DRIFT = 0.005  # m over the hold window
HOLD_WINDOW = 2.0         # s of simulation time
BOX_SLIP = 0.02           # m, motion of the box relative to the robot during the stop
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
EVIDENCE = evidence_dir('safety') / 'planar_base.json'


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        include_sim(mission_stack=True, scenario='p2_warehouse', locomotion_mode='planar',
                    mission='deliver_box', navigation=True, lift_m=0.14, seed=SEED, camera=False,
                    groot2=False, grasp_mode='assisted', grasp_assist=True,
                    object_source='sim_ground_truth',
                    kpi_output=str(evidence_dir('safety') / 'kpi_planar')),
        launch_testing.actions.ReadyToTest(),
    ])


def limits():
    """Return ({axis: max velocity}, {axis: stop deceleration}) of the base controller."""
    parameters = yaml.safe_load(
        (share('hl_control') / 'config' / 'controllers_planar.yaml').read_text())
    found = parameters['planar_base_controller']['ros__parameters']
    return ([float(v) for v in found['max_velocity']],
            [float(v) for v in found['stop_deceleration']])


class TestPlanarBase(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = SimClient('planar_base_test')
        node = cls.client.node
        cls.mission = ActionClient(node, ExecuteMission, '/hl/mission/execute')
        cls.estop_client = node.create_client(SetEStop, '/hl/safety/set_estop')
        cls.reset_client = node.create_client(SetEStop, '/hl/safety/reset')
        cls.resume_client = node.create_client(Trigger, '/hl/mission/resume')
        # /cmd_vel skips the velocity gate, so these tests see the limits of the base itself.
        cls.command_pub = node.create_publisher(TwistStamped, '/cmd_vel', 1)
        cls.teleop_pub = node.create_publisher(TwistStamped, '/cmd_vel_teleop', 1)
        cls.estop, cls.odometry, cls.box = None, [], None
        cls.step, cls.state = '', None
        node.create_subscription(Bool, '/hl/safety/estop', cls._on_estop, LATCHED)
        node.create_subscription(Odometry, '/odom', cls._on_odometry, 50)
        node.create_subscription(MissionStatus, '/hl/mission/status', cls._on_status, 10)
        node.create_subscription(TFMessage, '/hl/sim/ground_truth/poses', cls._on_poses, 10)
        cls.report = {'seed': SEED}

    @classmethod
    def tearDownClass(cls):
        EVIDENCE.write_text(json.dumps(cls.report, indent=2) + '\n')
        cls.client.destroy()
        rclpy.shutdown()

    @classmethod
    def _on_estop(cls, msg):
        cls.estop = msg.data

    @classmethod
    def _on_odometry(cls, msg):
        twist, pose = msg.twist.twist, msg.pose.pose
        cls.odometry.append({
            't': msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            'position': (pose.position.x, pose.position.y),
            'yaw': 2.0 * math.atan2(pose.orientation.z, pose.orientation.w),
            'velocity': (twist.linear.x, twist.linear.y, twist.angular.z)})

    @classmethod
    def _on_status(cls, msg):
        cls.step, cls.state = msg.current_step, msg.state

    @classmethod
    def _on_poses(cls, msg):
        for transform in msg.transforms:
            if transform.child_frame_id == 'box':
                point = transform.transform.translation
                cls.box = (point.x, point.y, point.z)

    # -- helpers -----------------------------------------------------------------------------
    def speed(self):
        return math.hypot(*self.odometry[-1]['velocity'][:2]) if self.odometry else 0.0

    def drive(self, velocity, seconds, publisher=None):
        """Command a velocity for some simulation time; return the odometry meanwhile."""
        start = len(self.odometry)
        begin = last = self.client.sim_now()
        self.command(velocity, publisher)
        while self.client.sim_now() - begin < seconds:
            rclpy.spin_once(self.client.node, timeout_sec=0.02)
            if self.client.sim_now() - last >= 0.05:
                last = self.client.sim_now()
                self.command(velocity, publisher)
        return self.odometry[start:]

    def command(self, velocity, publisher=None):
        message = TwistStamped()
        message.twist.linear.x, message.twist.linear.y, message.twist.angular.z = velocity
        (publisher or self.command_pub).publish(message)

    def box_in_hands(self):
        """Position of the box in the frame of the robot base."""
        base, box = self.odometry[-1], self.box
        dx, dy = box[0] - base['position'][0], box[1] - base['position'][1]
        cos, sin = math.cos(base['yaw']), math.sin(base['yaw'])
        return (cos * dx + sin * dy, -sin * dx + cos * dy, box[2])

    def start_mission(self, name):
        goal = ExecuteMission.Goal(mission_id=name, grasp_mode='assisted',
                                   object_source='sim_ground_truth')
        sent = self.mission.send_goal_async(goal)
        self.assertTrue(self.client.spin_until(sent.done, 30.0))
        return sent.result()

    def stop_while(self, step):
        """Engage the E-stop while the robot walks in `step`; return the measurements."""
        client = self.client
        self.assertTrue(client.spin_until(
            lambda: self.step == step and self.speed() > WALKING, 300.0),
            f'the robot never walked in {step}; last step {self.step}')
        speed, start, stop_sim = self.speed(), len(self.odometry) - 1, client.sim_now()
        response = client.call(self.estop_client, SetEStop.Request(
            engaged=True, reason=f'test: E-stop during {step}'))
        self.assertTrue(response.accepted and response.engaged)
        self.assertTrue(client.spin_until(lambda: self.speed() < STOPPED, 30.0))
        stopped_sim = client.sim_now()
        client.spin_sim(0.5)
        resting = self.odometry[-1]['position']
        origin = self.odometry[start]['position']
        # The base ignores commands as long as the stop is latched.
        held = self.drive((0.5, 0.0, 0.0), HOLD_WINDOW)
        return {
            'step': step, 'speed_at_stop_m_s': round(speed, 3),
            'standstill_after_sim_s': round(stopped_sim - stop_sim, 3),
            'stopping_distance_m': round(math.dist(origin, resting), 4),
            'drift_under_commands_m': round(
                max(math.dist(resting, o['position']) for o in held), 5)}

    def check_stop(self, stop):
        speed_limit, deceleration = (values[0] for values in limits())
        allowed = speed_limit * STOP_LATENCY + speed_limit ** 2 / (2.0 * deceleration)
        stop['allowed_distance_m'] = round(allowed, 4)
        self.assertLess(stop['stopping_distance_m'], allowed, stop)
        self.assertLess(stop['drift_under_commands_m'], STANDSTILL_DRIFT, stop)

    def reset(self):
        response = self.client.call(self.reset_client, SetEStop.Request(engaged=False))
        self.assertTrue(response.accepted, response.message)
        self.assertTrue(self.client.spin_until(lambda: self.estop is False, 5.0))

    def assert_paused(self):
        self.assertTrue(self.client.spin_until(
            lambda: self.state == MissionStatus.PAUSED, 5.0), 'the mission does not pause')

    # -- tests -------------------------------------------------------------------------------
    def test_1_limits_and_ownership(self):
        client = self.client
        self.assertTrue(self.mission.wait_for_server(timeout_sec=300.0))
        sets = activation_sets('planar')
        active = sets['sets'][sets['initial']] + sets['broadcasters']
        client.wait_for_states({**{n: 'active' for n in active},
                                **{n: 'inactive' for n in sets['inactive']}})
        owners = {name: [] for name in [*actuators(), *sets['extra_joints']]}
        for name, controller in client.controllers().items():
            if controller.state == 'active':
                for joint in {i.split('/')[0] for i in controller.claimed_interfaces}:
                    owners.setdefault(joint, []).append(name)
        self.assertEqual(len(owners), 32)
        self.assertFalse({j: c for j, c in owners.items() if len(c) != 1})
        self.assertTrue(client.spin_until(lambda: self.odometry and self.estop is False, 60.0))

        limit, _ = limits()
        peaks = {}
        for axis, command in enumerate(((-5.0, 0.0, 0.0), (0.0, 5.0, 0.0), (0.0, 0.0, 5.0))):
            trace = self.drive(command, 2.0)
            peaks[AXES[axis]] = max(abs(o['velocity'][axis]) for o in trace)
            self.assertLess(peaks[AXES[axis]], SPEED_MARGIN * limit[axis])
            self.assertGreater(peaks[AXES[axis]], 0.95 * limit[axis])   # full speed was reached
            # The commands end without a zero: the controller stops the base by itself.
            client.spin_sim(1.2)
            self.assertLess(max(map(abs, self.odometry[-1]['velocity'])), STOPPED)
        self.drive((-0.2, 0.0, 0.0), 1.5, self.teleop_pub)
        self.assertAlmostEqual(self.odometry[-1]['velocity'][0], -0.2, delta=0.02)
        # The operator lets go: the gate notices after 0.3 s, and the base brakes for 0.4 s.
        client.spin_sim(1.0)
        self.assertLess(self.speed(), STOPPED)
        self.report['limits'] = {
            'commanded': 5.0, 'limit': dict(zip(AXES, limit)),
            'peak': {axis: round(value, 4) for axis, value in peaks.items()}}

    def test_2_estop_while_walking(self):
        client = self.client
        handle = self.start_mission('estop_walking')
        self.assertTrue(handle.accepted)
        result_future = handle.get_result_async()
        stop = self.stop_while('walk_to_table')
        self.assert_paused()
        refused = self.start_mission('refused')
        stop['new_goal_while_latched_accepted'] = bool(refused.accepted)
        self.report['estop_while_walking'] = stop
        self.check_stop(stop)
        self.assertFalse(refused.accepted)

        self.reset()
        before = self.odometry[-1]['position']
        client.spin_sim(HOLD_WINDOW)
        stop['drift_after_reset_m'] = round(math.dist(before, self.odometry[-1]['position']), 5)
        self.assertLess(stop['drift_after_reset_m'], STANDSTILL_DRIFT, stop)
        self.assertAlmostEqual(
            self.drive((-0.2, 0.0, 0.0), 1.5, self.teleop_pub)[-1]['velocity'][0], -0.2,
            delta=0.02, msg='the base does not drive after the reset')
        client.spin_sim(1.0)
        self.assert_paused()
        handle.cancel_goal_async()
        self.assertTrue(client.spin_until(result_future.done, 60.0), 'mission did not end')
        self.assertEqual(result_future.result().result.state, MissionStatus.CANCELED)

    def test_3_estop_with_the_box(self):
        client = self.client
        handle = self.start_mission('estop_carrying')
        self.assertTrue(handle.accepted)
        result_future = handle.get_result_async()
        self.assertTrue(client.spin_until(
            lambda: self.step == 'walk_to_truck' or result_future.done(), 600.0))
        self.assertFalse(result_future.done(), 'the mission ended before the walk to the truck')
        before = self.box_in_hands()
        stop = self.stop_while('walk_to_truck')
        stop['box_slip_m'] = round(math.dist(before, self.box_in_hands()), 4)
        self.assert_paused()
        self.reset()
        resumed = client.call(self.resume_client, Trigger.Request())
        self.assertTrue(resumed.success, resumed.message)
        self.assertTrue(client.spin_until(result_future.done, 600.0), 'mission did not end')
        result = result_future.result().result
        stop['delivered_after_resume'] = bool(result.success)
        self.report['estop_with_the_box'] = stop
        self.check_stop(stop)
        self.assertLess(stop['box_slip_m'], BOX_SLIP, stop)
        self.assertTrue(result.success, result.failure_reason)
