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

"""The supervisor's watchdog decisions, driven by a fake clock."""

import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from hl_safety.watchdog import (  # noqa: E402, I100
    BASE, CAMERA, controller_fault, FREEZE, freeze_switch, is_frozen, LEGS, LIDAR, MISSION,
    ODOMETRY, POLICY, TRAJECTORY, Watchdog)

RUNNING = {LEGS: 'active', TRAJECTORY: 'active', FREEZE[0]: 'inactive',
           FREEZE[1]: 'inactive'}
FROZEN = {LEGS: 'active', TRAJECTORY: 'inactive', FREEZE[0]: 'active', FREEZE[1]: 'active'}


def started_watchdog():
    """Return a watchdog 20 s after start, past its 10 s grace, with fresh joint states."""
    watchdog = Watchdog(started=0.0, joint_timeout=1.5, startup_grace=10.0)
    watchdog.joint_state(20.0)
    return watchdog


def test_grace_period_suppresses_every_check():
    watchdog = Watchdog(started=0.0, joint_timeout=1.5, startup_grace=10.0)
    watchdog.joint_state(0.1)
    assert watchdog.poll(9.9, request_done=None, service_ready=False) == ('idle', None)


def test_stale_joint_states_engage_the_stop():
    watchdog = started_watchdog()
    assert watchdog.poll(21.5, None, True)[0] == 'request'
    action, reason = watchdog.poll(21.6, request_done=True, service_ready=True)
    assert action == 'engage' and 'joint_states stale' in reason


def test_lost_odometry_or_mission_manager_engages_the_stop():
    for name in (ODOMETRY, MISSION):
        watchdog = started_watchdog()
        watchdog.beat(name, 20.0)
        watchdog.joint_state(21.6)
        assert watchdog.poll(21.5, None, True)[0] == 'request'
        action, reason = watchdog.poll(21.6, request_done=True, service_ready=True)
        assert action == 'engage' and name in reason


def test_a_mission_that_ended_may_fall_silent():
    watchdog = started_watchdog()
    watchdog.beat(MISSION, 20.0)
    watchdog.forget(MISSION)
    watchdog.joint_state(25.0)
    assert watchdog.poll(25.0, None, True)[0] == 'request'


def test_lost_perception_is_reported_once_and_never_stops_the_robot():
    watchdog = started_watchdog()
    for name in (CAMERA, LIDAR):
        watchdog.beat(name, 20.0)
    assert watchdog.changes(21.0) == []
    watchdog.beat(CAMERA, 21.6)
    watchdog.joint_state(21.6)
    assert watchdog.changes(21.7) == [(LIDAR, True)]
    assert watchdog.changes(21.8) == []
    assert watchdog.poll(21.8, None, True)[0] == 'request'
    watchdog.beat(LIDAR, 22.0)
    assert watchdog.changes(22.1) == [(LIDAR, False)]


def test_fresh_joint_states_lead_to_a_controller_request():
    watchdog = started_watchdog()
    assert watchdog.poll(20.4, request_done=None, service_ready=True) == ('request', None)
    assert watchdog.poll(20.5, request_done=False, service_ready=True) == ('idle', None)


def test_missing_list_service_engages_after_grace():
    action, reason = started_watchdog().poll(20.2, request_done=None, service_ready=False)
    assert action == 'engage' and 'unavailable' in reason


def test_unanswered_list_request_engages_after_the_timeout():
    watchdog = started_watchdog()
    watchdog.poll(20.0, None, True)
    watchdog.joint_state(21.5)
    action, reason = watchdog.poll(21.6, request_done=False, service_ready=True)
    assert action == 'engage' and 'timed out' in reason


def test_finished_request_allows_the_next_one():
    watchdog = started_watchdog()
    watchdog.poll(20.0, None, True)
    watchdog.request_finished()
    assert watchdog.poll(20.5, None, True) == ('request', None)


def test_controller_faults():
    assert controller_fault(RUNNING) is None
    assert controller_fault(FROZEN) is None
    assert 'no response' in controller_fault(None)
    assert LEGS in controller_fault({**RUNNING, LEGS: 'inactive'})
    assert 'no active upper-body' in controller_fault({**RUNNING, TRAJECTORY: 'inactive'})


def test_the_walking_policy_owns_the_legs_of_a_walking_robot():
    walking = {**RUNNING, LEGS: 'inactive', POLICY: 'active'}
    assert controller_fault(walking, walking=True) is None
    assert LEGS in controller_fault(walking)                        # pinned and planar robots
    assert POLICY in controller_fault({**walking, POLICY: 'inactive'}, walking=True)
    assert controller_fault({**walking, POLICY: 'inactive', LEGS: 'active'}, walking=True) is None


def test_the_planar_base_needs_its_controller():
    assert BASE in controller_fault(RUNNING, planar=True)
    assert BASE in controller_fault({**RUNNING, BASE: 'inactive'}, planar=True)
    assert controller_fault({**RUNNING, BASE: 'active'}, planar=True) is None


def test_no_reset_while_the_base_moves():
    watchdog = Watchdog(0.0)
    watchdog.joint_state(1.0)
    assert 'moves' in watchdog.reset_blocker(1.0, False, base_speed=0.2)
    assert watchdog.reset_blocker(1.0, False, base_speed=0.001) is None


def test_no_reset_without_odometry():
    """Nobody can tell then whether the base stands still."""
    watchdog = started_watchdog()
    watchdog.beat(ODOMETRY, 10.0)
    assert 'odometry' in watchdog.reset_blocker(20.0, request_pending=False)


def test_freeze_switch_hands_the_upper_body_to_the_freeze_set():
    assert freeze_switch(RUNNING) == (list(FREEZE), [TRAJECTORY])
    assert freeze_switch(FROZEN) == ([], [])
    assert is_frozen(FROZEN) and not is_frozen(RUNNING)
    assert not is_frozen({**FROZEN, TRAJECTORY: 'active'})


def test_reset_needs_fresh_joint_states_and_no_pending_request():
    watchdog = started_watchdog()
    assert watchdog.reset_blocker(20.5, request_pending=False) is None
    assert 'not recovered' in watchdog.reset_blocker(20.5, request_pending=True)
    assert 'not fresh' in watchdog.reset_blocker(25.0, request_pending=False)
    assert 'not fresh' in Watchdog(0.0).reset_blocker(20.0, request_pending=False)


def test_latched_stop_finishes_a_pending_check():
    """Without this, a check in flight at the stop would block every reset."""
    watchdog = started_watchdog()
    assert watchdog.poll_latched(20.0, None) == 'idle'
    assert watchdog.poll(20.1, None, True) == ('request', None)
    assert watchdog.poll_latched(20.5, False) == 'idle'
    assert watchdog.poll_latched(20.6, True) == 'clear'


def test_latched_stop_asks_a_silent_controller_manager_again():
    watchdog = started_watchdog()
    watchdog.poll(20.1, None, True)
    assert watchdog.poll_latched(21.7, False) == 'request'
    assert watchdog.poll_latched(21.8, False) == 'idle'
    assert watchdog.reset_blocker(20.5, request_pending=True) is not None
