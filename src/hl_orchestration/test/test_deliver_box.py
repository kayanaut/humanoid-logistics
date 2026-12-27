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
The delivery mission: its steps and goals, its recoveries, a pause and a safe abort.

The real mission_manager runs trees/deliver_box.xml against mocks of the locomotion and the
manipulation skills, without Gazebo.
"""

import math
import os
import sys
import threading
import time
import unittest

from hl_msgs.action import ApproachObject, Retreat, SetPosture
from hl_msgs.msg import MissionStatus
from launch import LaunchDescription
from launch_ros.actions import Node as LaunchNode
import launch_testing.actions
import launch_testing.asserts
from nav2_msgs.action import NavigateToPose
import pytest
from rclpy.action import ActionServer, GoalResponse
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

sys.path.insert(0, os.path.dirname(__file__))
from mission_mocks import MissionTestCase, Mocks  # noqa: E402, I100

SLOT = (0.4, 2.73, 0.9)
# m, not the default, so that the tests see where each one goes.
VIEWING_DISTANCE, CHECKING_DISTANCE, STATION_DISTANCE = 0.45, 0.4, 0.7
SCENARIO = (
    'seed: 0\nstart_pose: [-0.2, 0.1, 0.0]\n'
    'pick_station: [2.0, 0.0, 0.0]\nplace_station: [0.4, 2.4, 1.570796]\n'
    f'slot_pose: [{SLOT[0]}, {SLOT[1]}, {SLOT[2]}, 1.570796]\n'
    'box:\n  name: box\n  size: [0.3, 0.2, 0.2]\n')
BOX_ON_TABLE = (2.31, 0.1, 0.85)
ALWAYS = range(100)
STEPS = ['walk_to_table', 'detect_object', 'approach_box', 'detect_parked', 'pick', 'leave_table',
         'walk_to_truck', 'approach_slot', 'locate_slot', 'place', 'leave_truck', 'relocate_slot',
         'check_delivery', 'clear_truck', 'walk_to_start']


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        LaunchNode(package='hl_orchestration', executable='mission_manager', output='screen',
                   parameters=[{'bt_xml': 'deliver_box', 'groot_enabled': False,
                                'viewing_distance': VIEWING_DISTANCE,
                                'checking_distance': CHECKING_DISTANCE,
                                'station_distance': STATION_DISTANCE}]),
        launch_testing.actions.ReadyToTest(),
    ])


class DeliveryMocks(Mocks):
    """Adds the locomotion skills; `fail` names the calls that go wrong: {skill: indices}."""

    scenario = SCENARIO

    def __init__(self):
        super().__init__()
        self.walking, self.released = threading.Event(), threading.Event()
        self.on_call = None
        for action, name, execute in (
                (NavigateToPose, '/navigate_to_pose', self._walk),
                (ApproachObject, '/hl/approach_object', self._approach),
                (Retreat, '/hl/retreat', self._retreat),
                (SetPosture, '/hl/manipulation/set_posture', self._set_posture)):
            ActionServer(self, action, name, execute, goal_callback=self._on_goal,
                         cancel_callback=self._cancel, callback_group=self.group)

    def _on_goal(self, _request):
        """Reject the first goals, as Nav2 does while it starts."""
        if self.silences:
            self.silences -= 1
            time.sleep(7.0)     # longer than the mission waits for an answer
            return GoalResponse.REJECT
        self.rejections -= 1
        return GoalResponse.ACCEPT if self.rejections < 0 else GoalResponse.REJECT

    def script(self, fail=None, hang=(), on_call=None, placed_at=None, pick=('ok',),
               place=('ok',), detect=True, rejections=0, silences=0):
        super().script(pick, place, detect)
        self.rejections, self.placed_at = rejections, placed_at
        self.silences = silences
        self.calls, self.fail, self.hang = [], fail or {}, list(hang)
        self.on_call = on_call or (lambda name, index: None)
        self.box = BOX_ON_TABLE
        self.walking.clear()
        self.released.clear()

    def count(self, name):
        return sum(call[0] == name for call in self.calls)

    def goals(self, name):
        return [goal for skill, goal in self.calls if skill == name]

    def _skill(self, handle, name):
        """Record the call; return True when it succeeded."""
        index = self.count(name)
        self.calls.append((name, handle.request))
        self.walking.set()
        self.on_call(name, index)
        if (name, index) in self.hang:
            while not handle.is_cancel_requested:
                if self.released.is_set():
                    handle.abort()      # the server stops by itself, as on an E-stop
                    return False
                time.sleep(0.02)
            handle.canceled()
            return False
        if index in self.fail.get(name, ()):
            handle.abort()
            return False
        time.sleep(0.1)
        handle.succeed()
        return True

    def _walk(self, handle):
        result = NavigateToPose.Result()
        turning = handle.request.pose.header.frame_id == 'base_footprint'
        if not self._skill(handle, 'look' if turning else 'walk'):
            result.error_code, result.error_msg = 9000, 'mock blocked'
        return result

    def _approach(self, handle):
        result = ApproachObject.Result()
        result.success = self._skill(handle, 'approach')
        result.failure_reason = '' if result.success else 'mock lost the box'
        return result

    def _retreat(self, handle):
        handle.publish_feedback(Retreat.Feedback(distance=handle.request.distance - 0.3))
        return Retreat.Result(success=self._skill(handle, 'retreat'))

    def _set_posture(self, handle):
        return SetPosture.Result(success=self._skill(handle, 'posture'))

    def _place(self, handle):
        result = super()._place(handle)
        if result.is_placed:
            center = handle.request.target_pose.pose.position
            self.box = self.placed_at or (center.x, center.y, center.z)
        return result


class TestDeliverBox(MissionTestCase):

    mocks_type = DeliveryMocks

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.pause, cls.resume = (cls.client.create_client(Trigger, f'/hl/mission/{name}')
                                 for name in ('pause', 'resume'))

    def call(self, client):
        self.assertTrue(client.wait_for_service(10.0))
        future = client.call_async(Trigger.Request())
        self.assertTrue(self.wait(future.done, 10.0))
        return future.result()

    def event_details(self, name):
        return [event.detail for event in self.events if event.name == name]

    def assert_failed(self, result, code, reason):
        self.assertEqual(result.state, MissionStatus.FAILED)
        self.assertEqual((result.failure_code, result.failure_reason), (code, reason))

    # -- a mission without faults ----------------------------------------------------------
    def test_01_steps_and_goals(self):
        self.statuses.clear()
        result = self.run_mission('delivery')
        self.assertTrue(result.success, result.failure_reason)
        self.assertEqual(result.failure_code, '')
        self.assertEqual(self.event_details('RECOVERY'), [])
        steps, progress = [], []
        for status in self.statuses:
            if status.state == MissionStatus.RUNNING and status.current_step in STEPS:
                progress.append(status.progress)
                if status.current_step not in steps:
                    steps.append(status.current_step)
        self.assertEqual(steps, [step for step in STEPS if step in steps])
        self.assertTrue({'walk_to_table', 'pick', 'place'} <= set(steps), steps)
        self.assertEqual(progress, sorted(progress))

        self.assertEqual([name for name, _ in self.mocks.calls],
                         ['walk', 'approach', 'retreat', 'walk', 'approach', 'retreat',
                          'posture', 'retreat', 'walk'])
        self.assertEqual([round(goal.distance, 2) for goal in self.mocks.goals('retreat')],
                         [STATION_DISTANCE, CHECKING_DISTANCE, 0.3])
        walk_1, box, _, walk_2, slot, _, posture, _, walk_3 = (
            request for _, request in self.mocks.calls)
        self.assertEqual(posture.posture, 'home')
        # A walk ends in front of its station, closer with empty hands, and faces the furniture.
        # The last one ends at the start.
        for walk, x, y, heading in ((walk_1, 1.55, 0.0, 0.0), (walk_2, 0.4, 1.7, math.pi / 2),
                                    (walk_3, -0.2, 0.1, 0.0)):
            self.assert_goal(walk, x, y, heading)
        # The first approach follows the measured box, the second one the known slot.
        self.assertEqual((box.object_id, slot.object_id), ('box', ''))
        for goal, (x, y, _), standoff in ((box, BOX_ON_TABLE, 0.30), (slot, SLOT, 0.33)):
            self.assertAlmostEqual(goal.target_pose.pose.position.x, x, places=3)
            self.assertAlmostEqual(goal.target_pose.pose.position.y, y, places=3)
            self.assertAlmostEqual(goal.standoff, standoff, places=3)

    def assert_goal(self, walk, x, y, heading):
        pose = walk.pose.pose
        self.assertEqual(walk.pose.header.frame_id, 'map')
        self.assertAlmostEqual(pose.position.x, x, places=3)
        self.assertAlmostEqual(pose.position.y, y, places=3)
        self.assertAlmostEqual(2 * math.atan2(pose.orientation.z, pose.orientation.w),
                               heading, places=3)

    def test_02_waits_for_a_server_that_still_rejects(self):
        """Nav2 offers its action before it is active, and rejects goals until then."""
        result = self.run_mission('early', rejections=3)
        self.assertTrue(result.success, result.failure_reason)
        self.assertEqual(self.mocks.count('walk'), 3)

    def test_02b_a_goal_without_an_answer_is_sent_again(self):
        """Seen on 2026-12-16: the middleware lost the answer to a goal."""
        result = self.run_mission('silent', silences=1)
        self.assertTrue(result.success, result.failure_reason)
        self.assertEqual(self.mocks.count('walk'), 3)

    # -- recoveries ------------------------------------------------------------------------
    def test_03_a_blocked_walk_is_repeated(self):
        self.statuses.clear()
        result = self.run_mission('blocked_once', fail={'walk': (0,)})
        self.assertTrue(result.success, result.failure_reason)
        self.assertEqual(self.mocks.count('walk'), 4)
        self.assertEqual(self.event_details('RECOVERY'),
                         ['go_to_table: walk_to_table failed: mock blocked; retry 1 of 2'])
        self.assertIn(MissionStatus.RECOVERING, [status.state for status in self.statuses])
        # The robot turns on the spot by more than the sector that a box hides.
        turn, = self.mocks.goals('look')
        self.assertEqual((turn.pose.pose.position.x, turn.pose.pose.position.y), (0.0, 0.0))
        self.assertGreater(2 * math.atan2(turn.pose.pose.orientation.z,
                                          turn.pose.pose.orientation.w), math.radians(90))

    def test_04_a_walk_gives_up_after_three_attempts(self):
        """A robot that cannot turn either still tries again."""
        result = self.run_mission('blocked', fail={'walk': ALWAYS, 'look': (0,)}, timeout=60.0)
        self.assert_failed(result, 'NAV', 'walk_to_table failed: mock blocked')
        self.assertEqual([name for name, _ in self.mocks.calls],
                         ['walk', 'look', 'walk', 'look', 'walk', 'posture'])

    def test_05_a_hidden_box_is_searched_from_a_second_place(self):
        def uncover(name, index):
            self.mocks.detect |= (name, index) == ('walk', 1)
        result = self.run_mission('hidden', detect=False, on_call=uncover, timeout=60.0)
        self.assertTrue(result.success, result.failure_reason)
        self.assert_goal(self.mocks.goals('walk')[1], 1.55, 0.25, 0.0)

    def test_06_a_missing_box_ends_the_mission(self):
        result = self.run_mission('missing', detect=False, timeout=90.0)
        self.assert_failed(result, 'NO_OBJECT', 'no fresh object detection on /hl/objects')
        self.assertEqual(self.mocks.count('walk'), 3)
        self.assertEqual(self.mocks.pick_calls, 0)

    def test_07_a_failed_approach_steps_back_and_parks_elsewhere(self):
        result = self.run_mission('lost_once', fail={'approach': (0,)})
        self.assertTrue(result.success, result.failure_reason)
        self.assertEqual([round(goal.standoff, 3) for goal in self.mocks.goals('approach')],
                         [0.30, 0.32, 0.33])
        self.assertAlmostEqual(self.mocks.goals('retreat')[0].distance, 0.2, places=3)

    def test_08_an_approach_gives_up_after_three_attempts(self):
        result = self.run_mission('lost', fail={'approach': ALWAYS})
        self.assert_failed(result, 'APPROACH', 'approach_box failed: mock lost the box')
        self.assertEqual(self.mocks.pick_calls, 0)
        self.assertEqual([round(goal.distance, 2) for goal in self.mocks.goals('retreat')],
                         [0.2, 0.2, STATION_DISTANCE])

    def test_09_a_pick_without_a_plan_parks_elsewhere(self):
        result = self.run_mission('plan', pick=('PLAN', 'PLAN', 'ok'))
        self.assertTrue(result.success, result.failure_reason)
        self.assertEqual([round(goal.standoff, 3) for goal in self.mocks.goals('approach')],
                         [0.30, 0.32, 0.29, 0.33])

    def test_10_a_pick_gives_up_after_three_attempts(self):
        for outcome, code in (('PLAN', 'PLAN'), ('slip', 'GRASP')):
            result = self.run_mission('no_pick', pick=3 * (outcome,))
            self.assert_failed(result, code, f'mock {outcome}')
            self.assertEqual((self.mocks.pick_calls, self.mocks.place_calls), (3, 0))

    def test_10b_a_held_box_is_not_approached_again(self):
        result = self.run_mission('held', pick=('grasped', 'ok'))
        self.assertTrue(result.success, result.failure_reason)
        self.assertEqual(self.mocks.pick_calls, 2)
        # One approach to the box and one to the slot, and no step back before the second pick.
        self.assertEqual([name for name, _ in self.mocks.calls],
                         ['walk', 'approach', 'retreat', 'walk', 'approach', 'retreat',
                          'posture', 'retreat', 'walk'])
        self.assertEqual(len(self.event_details('RECOVERY')), 1)

    def test_11_a_box_dropped_on_the_table_is_picked_again(self):
        def drop(name, index):
            if (name, index) == ('retreat', 0):
                self.mocks.show_arms('reaching')
        result = self.run_mission('dropped_once', on_call=drop, pick=('ok', 'ok'))
        self.assertTrue(result.success, result.failure_reason)
        self.assertEqual(self.mocks.pick_calls, 2)

    def test_12_a_box_dropped_on_the_way_stops_the_robot(self):
        def drop(name, index):
            if (name, index) == ('walk', 1):
                self.mocks.show_arms('reaching')
                self.mocks.box = (1.2, 0.9, 0.1)
        result = self.run_mission('dropped', on_call=drop, hang=[('walk', 1)])
        self.assert_failed(result, 'DROP', 'walk_to_truck failed: the robot lost the box')
        self.assertTrue(self.wait(lambda: self.mocks.cancels == 1, 5.0))
        self.assertEqual(self.mocks.place_calls, 0)
        self.assertEqual(self.mocks.calls[-1][0], 'posture')

    def test_12b_a_box_dropped_on_the_way_from_the_table_stops_the_step_back(self):
        def drop(name, index):
            if (name, index) == ('retreat', 0):
                self.mocks.show_arms('reaching')
        result = self.run_mission('dropped_leaving', on_call=drop, hang=[('retreat', 0)],
                                  pick=('ok', 'ok'))
        self.assertTrue(result.success, result.failure_reason)
        self.assertEqual((self.mocks.cancels, self.mocks.pick_calls), (1, 2))

    def test_12c_a_box_dropped_while_parking_at_the_truck_stops_the_robot(self):
        def drop(name, index):
            if (name, index) == ('approach', 1):
                self.mocks.show_arms('reaching')
                self.mocks.box = (0.4, 2.0, 0.1)
        result = self.run_mission('dropped_parking', on_call=drop, hang=[('approach', 1)])
        self.assert_failed(result, 'DROP', 'approach_slot failed: the robot lost the box')
        self.assertEqual((self.mocks.cancels, self.mocks.place_calls), (1, 0))

    def test_13_a_box_on_the_floor_is_not_picked_again(self):
        def drop(name, index):
            if (name, index) == ('retreat', 0):
                self.mocks.show_arms('reaching')
                self.mocks.box = (1.9, 0.0, 0.1)
        result = self.run_mission('floor', on_call=drop)
        self.assertEqual((result.state, result.failure_code), (MissionStatus.FAILED, 'DROP'))
        self.assertEqual(self.mocks.pick_calls, 1)

    def test_14_a_failed_place_parks_elsewhere(self):
        result = self.run_mission('place_once', place=('PLAN', 'ok'))
        self.assertTrue(result.success, result.failure_reason)
        self.assertEqual([round(goal.standoff, 3) for goal in self.mocks.goals('approach')],
                         [0.30, 0.33, 0.35])

    def test_15_box_beside_its_slot_fails(self):
        result = self.run_mission('beside', placed_at=(SLOT[0] + 0.08, SLOT[1], SLOT[2]))
        self.assertEqual((result.state, result.failure_code),
                         (MissionStatus.FAILED, 'MISPLACED'))
        self.assertIn('is_placed failed: the box stands 0.08', result.failure_reason)

    # -- safe abort ------------------------------------------------------------------------
    def test_16_a_box_that_cannot_be_placed_goes_back_to_the_table(self):
        result = self.run_mission('set_down', place=('slip', 'slip', 'slip', 'ok'))
        self.assert_failed(result, 'PLACE', 'mock slip')
        self.assertEqual(self.event_details('SAFE_ABORT'), ['PLACE: mock slip'])
        self.assert_goal(self.mocks.goals('walk')[-1], 1.3, 0.0, 0.0)
        for value, expected in zip(self.mocks.box, BOX_ON_TABLE):
            self.assertAlmostEqual(value, expected, places=3)
        self.assertEqual(self.mocks.calls[-1][0], 'posture')

    def test_17_a_box_that_cannot_go_back_stays_in_the_hands(self):
        result = self.run_mission('stuck', fail={'walk': range(1, 100)}, timeout=90.0)
        self.assert_failed(result, 'NAV', 'walk_to_truck failed: mock blocked; safe abort: '
                           'walk_back_to_table failed: mock blocked; the robot still holds the '
                           'box')
        self.assertEqual((self.mocks.count('walk'), self.mocks.count('posture')), (6, 0))

    # -- E-stop and pause --------------------------------------------------------------------
    def engage(self, engaged):
        self.mocks.estop_pub.publish(Bool(data=engaged))

    def paused(self):
        return self.statuses[-1].state == MissionStatus.PAUSED

    def test_18_estop_pauses_until_the_operator_resumes(self):
        self.mocks.script(hang=[('walk', 1)])
        handle = self.send('estop')
        self.assertTrue(self.wait(lambda: self.mocks.count('walk') == 2, 30.0))
        self.engage(True)
        self.assertTrue(self.wait(lambda: self.mocks.cancels == 1 and self.paused(), 5.0))
        self.assertEqual(self.statuses[-1].message, 'E-stop engaged: reset it, then resume')
        answer = self.call(self.resume)
        self.assertEqual((answer.success, answer.message),
                         (False, 'the E-stop is engaged: reset it first'))
        # The reset alone must not move the robot.
        self.engage(False)
        self.assertTrue(self.wait(
            lambda: self.statuses[-1].message == 'paused: resume to continue', 5.0))
        time.sleep(1.0)
        self.assertTrue(self.paused())
        self.assertEqual(self.mocks.count('walk'), 2)
        self.assertTrue(self.call(self.resume).success)
        result = self.finish(handle)
        self.assertTrue(result.success, result.failure_reason)
        walks = self.mocks.goals('walk')
        self.assertEqual(walks[1].pose.pose, walks[2].pose.pose)
        self.assertEqual((len(walks), self.mocks.pick_calls), (4, 1))
        self.assertEqual(self.event_details('RECOVERY'), [])

    def test_19_a_skill_that_fails_on_the_estop_keeps_its_retries(self):
        """The locomotion server reacts to the E-stop too, and can be faster than the mission."""
        for delay in (0.0, 0.01, 0.05, 0.15):
            self.mocks.script(hang=[('walk', 0)])
            handle = self.send('estop_race')
            self.assertTrue(handle.accepted)
            self.assertTrue(self.wait(self.mocks.walking.is_set, 30.0))
            self.mocks.released.set()
            time.sleep(delay)
            self.engage(True)
            self.assertTrue(self.wait(self.paused, 5.0))
            time.sleep(0.5)
            self.assertEqual(self.mocks.count('walk'), 1)
            self.engage(False)
            self.assertTrue(self.wait(lambda: self.call(self.resume).success, 5.0))
            result = self.finish(handle)
            self.assertTrue(result.success, result.failure_reason)
            self.assertEqual(self.event_details('RECOVERY'), [])
            self.assertEqual(self.mocks.count('walk'), 4)

    def test_19b_an_estop_during_an_operator_pause_still_needs_its_reset(self):
        self.mocks.script(hang=[('walk', 0)])
        handle = self.send('estop_in_pause')
        self.assertTrue(self.wait(self.mocks.walking.is_set, 30.0))
        self.assertTrue(self.call(self.pause).success)
        self.engage(True)
        self.assertTrue(self.wait(lambda: 'E-stop' in self.statuses[-1].message, 5.0))
        self.assertFalse(self.call(self.resume).success)
        self.engage(False)
        self.assertTrue(self.wait(lambda: self.call(self.resume).success, 5.0))
        self.assertTrue(self.finish(handle).success)

    def test_19c_an_estop_during_the_safe_abort_pauses_it(self):
        self.mocks.script(fail={'walk': [0, 1, 2]}, hang=[('posture', 0)])
        handle = self.send('estop_in_abort')
        self.assertTrue(self.wait(lambda: self.mocks.count('posture') == 1, 60.0))
        self.engage(True)
        self.assertTrue(self.wait(lambda: self.mocks.cancels == 1 and self.paused(), 5.0))
        self.engage(False)
        self.assertTrue(self.wait(lambda: self.call(self.resume).success, 5.0))
        self.assert_failed(self.finish(handle), 'NAV', 'walk_to_table failed: mock blocked')
        self.assertEqual(self.mocks.count('posture'), 2)

    def test_20_a_pause_stops_the_robot_and_a_resume_continues(self):
        self.statuses.clear()
        self.mocks.script(hang=[('walk', 1)])
        handle = self.send('pause')
        self.assertTrue(self.wait(lambda: self.mocks.count('walk') == 2, 30.0))
        self.assertTrue(self.call(self.pause).success)
        self.assertFalse(self.call(self.pause).success)
        self.assertTrue(self.wait(lambda: self.mocks.cancels == 1, 5.0))
        time.sleep(1.0)
        self.assertEqual(self.mocks.count('walk'), 2)
        self.assertEqual((self.statuses[-1].state, self.statuses[-1].current_step),
                         (MissionStatus.PAUSED, 'walk_to_truck'))
        self.assertTrue(self.call(self.resume).success)
        result = self.finish(handle)
        self.assertTrue(result.success, result.failure_reason)
        walks = self.mocks.goals('walk')
        self.assertEqual(walks[1].pose.pose, walks[2].pose.pose)
        self.assertEqual((len(walks), self.mocks.pick_calls), (4, 1))
        self.assertEqual(self.event_details('RECOVERY'), [])

    def test_20b_a_resumed_retreat_walks_only_the_rest(self):
        """Walking the full distance again took the box out of sight (E-stop campaign, seed 7)."""
        self.mocks.script(hang=[('retreat', 1)])
        handle = self.send('pause_retreat')
        self.assertTrue(self.wait(lambda: self.mocks.count('retreat') == 2, 30.0))
        time.sleep(0.5)
        self.assertTrue(self.call(self.pause).success)
        self.assertTrue(self.wait(lambda: self.mocks.cancels == 1, 5.0))
        self.assertTrue(self.call(self.resume).success)
        result = self.finish(handle)
        self.assertTrue(result.success, result.failure_reason)
        self.assertEqual([round(goal.distance, 2) for goal in self.mocks.goals('retreat')],
                         [STATION_DISTANCE, CHECKING_DISTANCE, 0.1, 0.3])

    def test_21_a_paused_mission_can_be_canceled(self):
        self.mocks.script(hang=[('walk', 0)])
        handle = self.send('cancel')
        self.assertTrue(self.wait(self.mocks.walking.is_set, 30.0))
        self.assertTrue(self.call(self.pause).success)
        handle.cancel_goal_async()
        result = self.finish(handle)
        self.assertEqual((result.state, result.failure_code),
                         (MissionStatus.CANCELED, 'CANCELED'))
        self.assertEqual(self.mocks.count('posture'), 0)

    def test_22_without_a_mission_there_is_nothing_to_pause(self):
        time.sleep(0.5)
        for client in (self.pause, self.resume):
            answer = self.call(client)
            self.assertEqual((answer.success, answer.message), (False, 'no mission is running'))

    def test_99_the_mission_manager_is_stopped_during_a_mission(self):
        """Run last: the launch ends while this mission still waits for its first walk."""
        self.mocks.script(hang=[('walk', 0)])
        self.send('interrupted')
        self.assertTrue(self.wait(self.mocks.walking.is_set, 30.0))
        self.mocks.released.set()


@launch_testing.post_shutdown_test()
class AfterShutdown(unittest.TestCase):

    def test_a_stop_during_a_mission_is_no_crash(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
