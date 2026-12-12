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
Joint ownership at run time (gate G0, architecture §6.3).

* After bring-up the initial activation set and the broadcasters are active, the upper-body
  trajectory controller is inactive, and the command interfaces of each of the 29 joints are
  claimed by exactly one controller.
* Activating the upper-body trajectory controller without releasing the arm and waist-yaw freeze
  controllers is refused by a STRICT switch, and nothing changes.
* The freeze controllers and the trajectory controller swap in one STRICT switch, the trajectory
  controller executes a short arm motion (a partial goal: arms only), and the upper body swaps
  back. No joint jumps at either swap (bumpless transfer) and ownership stays complete
  throughout.
Evidence: $HL_EVIDENCE_DIR/ownership/report.json.
"""

import json
import os
import sys
import unittest

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from launch import LaunchDescription
import launch_testing.actions
import pytest
import rclpy
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectoryPoint

sys.path.insert(0, os.path.dirname(__file__))
from sim_test_utils import (  # noqa: E402, I100
    activation_sets, actuators, evidence_dir, include_sim, share, SimClient, stand_posture)

ARM_MOTION = {'left_elbow_joint': 0.3, 'right_elbow_joint': 0.3,
              'left_shoulder_pitch_joint': -0.2, 'right_shoulder_pitch_joint': -0.2}
JUMP_TOLERANCE = 0.01  # rad


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        # The P0 cell: the arm motion starts from 'stand', whose hands would sit under the P1
        # table top.
        include_sim(camera=False, lidar=False, world=share('hl_gazebo') / 'worlds' / 'cell.sdf'),
        launch_testing.actions.ReadyToTest(),
    ])


class TestOwnership(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = SimClient('ownership_test')

    @classmethod
    def tearDownClass(cls):
        cls.client.destroy()
        rclpy.shutdown()

    def owners(self):
        """{joint: [controllers claiming one of its command interfaces]} of active controllers."""
        owners = {name: [] for name in actuators()}
        for name, controller in self.client.controllers().items():
            if controller.state != 'active':
                continue
            for joint in {i.split('/')[0] for i in controller.claimed_interfaces}:
                owners.setdefault(joint, []).append(name)
        return owners

    def assert_single_owner(self, label):
        owners = self.owners()
        bad = {j: c for j, c in owners.items() if len(c) != 1}
        self.assertFalse(bad, f'{label}: joints without exactly one owner: {bad}')
        return owners

    def positions(self):
        msg = self.client.latest
        return dict(zip(msg.name, msg.position))

    def max_jump(self, joints, settle=0.5):
        """Largest arm joint motion over `settle` s after a switch."""
        before = self.positions()
        self.client.spin_for(settle)
        after = self.positions()
        return max(abs(after[j] - before[j]) for j in joints)

    def test_ownership(self):
        client = self.client
        sets = activation_sets()
        initial = sets['sets'][sets['initial']]
        acquired = sets['sets']['upper_body_acquired']
        freeze, enter = sets['swaps'][0]
        (trajectory,) = enter
        states = client.wait_for_states(
            {**{n: 'active' for n in initial + sets['broadcasters']},
             **{n: 'inactive' for n in sets['inactive']}})
        self.assertTrue(client.spin_until(lambda: client.latest is not None, 60))
        report = {'states_after_bringup': states}
        report['owners_after_bringup'] = self.assert_single_owner('after bring-up')
        upper_joints = [j for j, c in report['owners_after_bringup'].items()
                        if c[0] in freeze]
        self.assertEqual(len(upper_joints), 15)
        arm_joints = [j for j in upper_joints if j != 'waist_yaw_joint']

        # Double ownership is refused and changes nothing.
        self.assertFalse(client.switch(activate=[trajectory]))
        self.assertEqual(client.controllers()[trajectory].state, 'inactive')
        for name in freeze:
            self.assertEqual(client.controllers()[name].state, 'active')
        self.assert_single_owner('after the refused switch')

        # Swap to the trajectory controller in one STRICT switch.
        self.assertTrue(client.switch(activate=[trajectory], deactivate=freeze))
        report['jump_to_trajectory'] = self.max_jump(upper_joints)
        report['owners_arms_acquired'] = self.assert_single_owner('arms acquired')
        self.assertEqual(sorted(n for n, c in client.controllers().items()
                                if c.state == 'active' and n not in sets['broadcasters']),
                         sorted(acquired))

        # A short arm motion through the trajectory controller.
        report['trajectory'] = self.run_arm_motion(trajectory, arm_joints)

        # And back to the freeze controller, once the arms have settled at the final point.
        client.spin_for(1.5)
        self.assertTrue(client.switch(activate=freeze, deactivate=[trajectory]))
        report['jump_to_freeze'] = self.max_jump(upper_joints)
        report['owners_after_swap_back'] = self.assert_single_owner('after the swap back')

        out = evidence_dir('ownership')
        (out / 'report.json').write_text(json.dumps(report, indent=1, default=str))
        self.assertLess(report['jump_to_trajectory'], JUMP_TOLERANCE)
        self.assertLess(report['jump_to_freeze'], JUMP_TOLERANCE)

    def run_arm_motion(self, controller, arm_joints):
        client = self.client
        action = ActionClient(client.node, FollowJointTrajectory,
                              f'/{controller}/follow_joint_trajectory')
        self.assertTrue(action.wait_for_server(timeout_sec=30))
        start = self.positions()
        stand = stand_posture()
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = arm_joints
        for seconds, scale in ((1.5, 1.0), (3.0, 0.0)):
            point = JointTrajectoryPoint()
            point.positions = [stand[j] + scale * ARM_MOTION.get(j, 0.0) for j in arm_joints]
            point.velocities = [0.0] * len(arm_joints)
            point.time_from_start = Duration(sec=int(seconds), nanosec=int(seconds % 1 * 1e9))
            goal.trajectory.points.append(point)
        future = action.send_goal_async(goal)
        self.assertTrue(client.spin_until(future.done, 30))
        handle = future.result()
        self.assertTrue(handle.accepted)
        peak = {j: 0.0 for j in ARM_MOTION}

        result_future = handle.get_result_async()

        def done():
            positions = self.positions()
            for j in ARM_MOTION:
                peak[j] = max(peak[j], abs(positions[j] - start[j]))
            return result_future.done()
        self.assertTrue(client.spin_until(done, 60, 0.01))
        result = result_future.result().result
        self.assertEqual(result.error_code, FollowJointTrajectory.Result.SUCCESSFUL,
                         result.error_string)
        # Each moved joint reached at least 80 % of its commanded excursion.
        for joint, excursion in ARM_MOTION.items():
            self.assertGreater(peak[joint], 0.8 * abs(excursion), joint)
        action.destroy()
        return {'error_code': result.error_code, 'peak_excursion': peak}
