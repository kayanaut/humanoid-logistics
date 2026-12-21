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
E-stop and watchdog during a pick (issue #7, safety tiers T1 and T2, architecture §8).

The P1 stack runs seed 49 with the assisted grasp and ground-truth box poses.

* test_1: an operator E-stop while the Pick lifts the box. The stop latches, the freeze
  controllers take the upper body in one STRICT switch, the arms hold (joint drift over 2 s of
  simulation time), the HAL keeps every effort within its URDF limit (T1), and the mission
  pauses. A new mission is refused, and so is a resume before the reset. The reset alone moves
  nothing; after the resume the Pick continues with the box in the hands, and the mission ends.
* test_2: the watchdog. With joint_state_broadcaster deactivated, /joint_states goes stale as if
  controller_manager had stalled, and the supervisor engages the stop by itself.
Evidence: $HL_EVIDENCE_DIR/safety/estop_during_pick.json.
"""

import json
import os
import sys
import time
import unittest
import xml.etree.ElementTree as ET

from hl_msgs.action import ExecuteMission, Pick
from hl_msgs.msg import MissionEvent, MissionStatus
from hl_msgs.srv import SetEStop
from launch import LaunchDescription
import launch_testing.actions
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

sys.path.insert(0, os.path.dirname(__file__))
from sim_test_utils import evidence_dir, include_sim, SimClient  # noqa: E402, I100

SEED = 49
TRAJECTORY = 'upper_body_trajectory_controller'
FREEZE = ('arms_freeze_controller', 'waist_yaw_freeze_controller')
HOLD_DRIFT = 0.02    # rad, largest upper-body joint motion over the hold window
HOLD_WINDOW = 2.0    # s of simulation time
LIFTED = 0.02        # m the box rises before the stop
SETTLE = 0.5         # s of simulation time between the switch and the hold window
WATCHDOG_LIMIT = 3.0  # s: joint_state_timeout 1.5 s + one 0.5 s period + discovery margin
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
EVIDENCE = evidence_dir('safety') / 'estop_during_pick.json'


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        include_sim(mission_stack=True, seed=SEED, camera=False, lidar=False, groot2=False,
                    grasp_mode='assisted', grasp_assist=True,
                    object_source='sim_ground_truth',
                    kpi_output=str(evidence_dir('safety') / 'kpi')),
        launch_testing.actions.ReadyToTest(),
    ])


def effort_limits():
    """{joint: effort limit [N m]} from the URDF the HAL reads."""
    from hl_manipulation.robot_model import robot_urdf
    limits = {}
    for joint in ET.fromstring(robot_urdf()).iter('joint'):
        limit = joint.find('limit')
        if limit is not None and limit.get('effort'):
            limits[joint.get('name')] = float(limit.get('effort'))
    return limits


class TestEStopDuringPick(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = SimClient('estop_test')
        node = cls.client.node
        cls.mission = ActionClient(node, ExecuteMission, '/hl/mission/execute')
        cls.estop_client = node.create_client(SetEStop, '/hl/safety/set_estop')
        cls.reset_client = node.create_client(SetEStop, '/hl/safety/reset')
        cls.resume_client = node.create_client(Trigger, '/hl/mission/resume')
        cls.estop, cls.mission_state = None, None
        cls.events = []
        cls.pick_stages = []
        cls.box_z = []
        node.create_subscription(Bool, '/hl/safety/estop', cls._on_estop, LATCHED)
        node.create_subscription(MissionStatus, '/hl/mission/status', cls._on_status, 10)
        node.create_subscription(MissionEvent, '/hl/events', cls.events.append, 50)
        node.create_subscription(Pick.Impl.FeedbackMessage,
                                 '/hl/manipulation/pick/_action/feedback',
                                 lambda m: cls.pick_stages.append(m.feedback.stage), 10)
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
    def _on_status(cls, msg):
        cls.mission_state = msg.state

    @classmethod
    def _on_poses(cls, msg):
        for transform in msg.transforms:
            if transform.child_frame_id == 'box':
                cls.box_z.append(transform.transform.translation.z)

    def call(self, client, engaged, reason=''):
        return self.client.call(client, SetEStop.Request(engaged=engaged, reason=reason))

    def upper_states(self):
        states = {n: c.state for n, c in self.client.controllers().items()}
        return {n: states.get(n) for n in (TRAJECTORY, *FREEZE)}

    def frozen(self):
        states = self.upper_states()
        return states[TRAJECTORY] != 'active' and all(states[n] == 'active' for n in FREEZE)

    def test_1_estop_during_lift(self):
        client = self.client
        self.assertTrue(self.mission.wait_for_server(timeout_sec=300.0),
                        'mission action server did not start')
        self.assertTrue(client.spin_until(lambda: self.estop is False, 60.0))
        client.record = True

        goal = ExecuteMission.Goal(mission_id='estop_test', grasp_mode='assisted',
                                   object_source='sim_ground_truth')
        sent = self.mission.send_goal_async(goal)
        self.assertTrue(client.spin_until(sent.done, 30.0))
        handle = sent.result()
        self.assertTrue(handle.accepted, 'mission goal rejected before the E-stop')
        result_future = handle.get_result_async()

        self.assertTrue(client.spin_until(lambda: 'lift' in self.pick_stages, 300.0),
                        f'the Pick never reached its lift stage: {self.pick_stages}')
        # Stop while the arms carry the box upwards, not while the lift is still planned.
        box_rest = self.box_z[-1]
        self.assertTrue(client.spin_until(lambda: self.box_z[-1] > box_rest + LIFTED, 60.0),
                        'the box did not rise during the lift')
        box_before = self.box_z[-1]
        stop_sim = client.sim_now()
        stop_wall = time.monotonic()
        response = self.call(self.estop_client, True, 'test: E-stop during lift')
        self.assertTrue(response.accepted and response.engaged)
        self.assertTrue(client.spin_until(lambda: self.estop is True, 5.0))
        self.assertTrue(client.spin_until(self.frozen, 10.0, period=0.2),
                        f'freeze controllers did not take over: {self.upper_states()}')
        frozen_sim = client.sim_now()
        frozen_wall = time.monotonic()

        settle_start = len(client.joint_states)
        client.spin_sim(SETTLE)
        settle = client.joint_states[settle_start:]
        start = len(client.joint_states)
        client.spin_sim(HOLD_WINDOW)
        window = client.joint_states[start:]
        upper = [n for n in window[0].name
                 if any(k in n for k in ('shoulder', 'elbow', 'wrist', 'waist_yaw'))]
        first = dict(zip(window[0].name, window[0].position))
        drift = {n: max(abs(dict(zip(m.name, m.position))[n] - first[n]) for m in window)
                 for n in upper}
        settle_first = dict(zip(settle[0].name, settle[0].position))
        settle_motion = max(abs(dict(zip(m.name, m.position))[n] - settle_first[n])
                            for m in settle for n in upper)

        self.assertTrue(client.spin_until(
            lambda: self.mission_state == MissionStatus.PAUSED, 10.0), 'mission did not pause')

        limits = effort_limits()
        ratio = {}
        for msg in client.joint_states:
            for name, effort in zip(msg.name, msg.effort):
                if name in limits:
                    ratio[name] = max(ratio.get(name, 0.0), abs(effort) / limits[name])
        client.record = False

        rejected = self.mission.send_goal_async(goal)
        self.assertTrue(client.spin_until(rejected.done, 30.0))
        early = client.call(self.resume_client, Trigger.Request())
        reset = self.call(self.reset_client, False)
        self.assertTrue(client.spin_until(lambda: self.estop is False, 5.0), reset.message)
        after_stop = self.upper_states()
        client.record = True
        start = len(client.joint_states)
        client.spin_sim(HOLD_WINDOW)
        rest = client.joint_states[start:]
        client.record = False
        first = dict(zip(rest[0].name, rest[0].position))
        reset_drift = max(abs(dict(zip(m.name, m.position))[n] - first[n])
                          for m in rest for n in upper)
        paused_after_reset = self.mission_state == MissionStatus.PAUSED
        box_end = self.box_z[-1]

        resumed = client.call(self.resume_client, Trigger.Request())
        self.assertTrue(resumed.success, resumed.message)
        self.assertTrue(client.spin_until(result_future.done, 300.0), 'mission did not end')
        result = result_future.result().result

        worst = max(drift, key=drift.get)
        self.report['operator_estop'] = {
            'pick_stages_seen': sorted(set(self.pick_stages)),
            'stop_to_frozen_sim_s': round(frozen_sim - stop_sim, 3),
            'stop_to_frozen_wall_s': round(frozen_wall - stop_wall, 3),
            'controllers_after_stop': after_stop,
            'hold_window_s': HOLD_WINDOW,
            'max_drift_rad': round(drift[worst], 5), 'max_drift_joint': worst,
            'motion_during_settle_rad': round(settle_motion, 5),
            'box_z_at_rest_m': box_rest,
            'box_z_at_stop_m': box_before,
            'box_z_end_m': box_end,
            'max_effort_to_limit_ratio': round(max(ratio.values()), 4),
            'resume_before_reset_accepted': bool(early.success),
            'resume_before_reset_message': early.message,
            'drift_after_reset_rad': round(reset_drift, 5),
            'paused_after_reset': paused_after_reset,
            'mission_state_after_resume': int(result.state),
            'mission_failure_reason': result.failure_reason,
            'new_goal_while_latched_accepted': bool(rejected.result().accepted),
            'reset_accepted': bool(reset.accepted), 'reset_message': reset.message,
            'events': [(e.name, e.detail) for e in self.events if e.name.startswith('ESTOP')],
        }
        self.assertLess(drift[worst], HOLD_DRIFT, self.report['operator_estop'])
        self.assertLessEqual(max(ratio.values()), 1.0 + 1e-6)
        self.assertGreater(box_end, box_rest + LIFTED / 2, 'the box dropped')
        self.assertFalse(rejected.result().accepted)
        self.assertFalse(early.success)
        self.assertTrue(reset.accepted, reset.message)
        self.assertTrue(paused_after_reset, 'the reset alone continued the mission')
        self.assertLess(reset_drift, HOLD_DRIFT)
        self.assertEqual(result.state, MissionStatus.SUCCEEDED, result.failure_reason)

    def test_2_watchdog_on_stale_joint_states(self):
        client = self.client
        self.assertTrue(client.spin_until(lambda: self.estop is False, 30.0))
        self.events.clear()
        self.assertTrue(client.switch(deactivate=['joint_state_broadcaster']))
        stale_wall = time.monotonic()
        engaged = client.spin_until(lambda: self.estop is True, 15.0)
        engage_wall = time.monotonic() - stale_wall
        self.assertTrue(client.spin_until(self.frozen, 10.0, period=0.2))
        reasons = [e.detail for e in self.events if e.name == 'ESTOP_ENGAGED']
        refused = self.call(self.reset_client, False)
        self.assertTrue(client.switch(activate=['joint_state_broadcaster']))
        client.spin_sim(1.0)
        reset = self.call(self.reset_client, False)
        self.report['watchdog'] = {
            'trigger': 'joint_state_broadcaster deactivated',
            'engaged': engaged, 'engage_after_wall_s': round(engage_wall, 3),
            'reasons': reasons,
            'reset_while_stale_accepted': bool(refused.accepted),
            'reset_while_stale_message': refused.message,
            'reset_after_recovery_accepted': bool(reset.accepted),
        }
        self.assertTrue(engaged)
        self.assertLess(engage_wall, WATCHDOG_LIMIT)
        self.assertTrue(any('joint_states stale' in r for r in reasons), reasons)
        self.assertFalse(refused.accepted)
        self.assertTrue(reset.accepted, reset.message)
