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
"""When a MoveIt move is repeated, and when its cancel goes out."""

import asyncio
import itertools
from types import SimpleNamespace

import pytest

pytest.importorskip('moveit_msgs')
from hl_manipulation import moveit_executor  # noqa: E402, I100
from hl_manipulation.kinematics import UPPER_BODY_JOINTS  # noqa: E402, I100
from hl_manipulation.moveit_executor import (  # noqa: E402, I100
    ABORT_GRACE, CANCEL_DELAY, CONNECT_ATTEMPTS, ControllerNotConnected, MoveItExecutor,
    MovePlanError, UNMOVED)


@pytest.fixture
def executor(monkeypatch):
    monkeypatch.setattr(moveit_executor, 'ActionClient', lambda *_: None)
    monkeypatch.setattr(moveit_executor.time, 'sleep', lambda _: None)
    logger = SimpleNamespace(warning=lambda _: None)
    return MoveItExecutor(SimpleNamespace(
        get_logger=lambda: logger, estop_engaged=False,
        joints=dict.fromkeys(UPPER_BODY_JOINTS, 0.2)))


def script(executor, *outcomes):
    """Let each planning request raise or return the next outcome; return the request log."""
    calls, remaining = [], list(outcomes)

    async def move_once(*arguments):
        calls.append(arguments)
        outcome = remaining.pop(0)
        if isinstance(outcome, Exception):
            raise outcome
        return outcome
    executor._move_once = move_once
    return calls


def test_first_move_waits_for_the_controller(executor):
    calls = script(executor, ControllerNotConnected('late'), ControllerNotConnected('late'), 'ok')
    assert asyncio.run(executor.move([0.0])) == 'ok'
    assert len(calls) == 3 and executor.connected


def test_a_controller_that_never_comes_is_an_error(executor):
    calls = script(executor, *[ControllerNotConnected('late')] * CONNECT_ATTEMPTS)
    with pytest.raises(MovePlanError):
        asyncio.run(executor.move([0.0]))
    assert len(calls) == CONNECT_ATTEMPTS and not executor.connected


def test_other_failures_are_not_repeated(executor):
    calls = script(executor, MovePlanError('move_group planning failed'))
    with pytest.raises(MovePlanError):
        asyncio.run(executor.move([0.0]))
    assert len(calls) == 1


def test_a_move_that_started_is_never_repeated(executor):
    """Arms that moved may hold a box or stand in its way: only an unmoved robot may retry."""
    before = dict(executor.node.joints)
    assert executor._unmoved(before)
    assert not executor._unmoved({})
    executor.node.joints = dict(before, left_elbow_joint=0.2 + 2 * UNMOVED)
    assert not executor._unmoved(before)


@pytest.mark.parametrize('engaged, delay', ((False, CANCEL_DELAY), (True, ABORT_GRACE)))
def test_a_cancel_gives_the_stopped_controller_time_to_report(executor, monkeypatch, engaged,
                                                              delay):
    """A cancel in the 50 ms after the controller was deactivated leaves move_group waiting."""
    ticks, canceled_at = itertools.count(), []
    monkeypatch.setattr(moveit_executor.time, 'monotonic', lambda: 0.01 * next(ticks))
    monkeypatch.setattr(moveit_executor, 'Deadline',
                        lambda *_: SimpleNamespace(expired=lambda: False))
    executor.node.estop_engaged = engaged
    executor.node.get_clock = lambda: None
    future = SimpleNamespace(done=lambda: bool(canceled_at), result=lambda: 'ended')
    sent = SimpleNamespace(
        get_result_async=lambda: future,
        cancel_goal_async=lambda: canceled_at.append(0.01 * next(ticks)))
    assert executor._wait_for_result(sent, lambda: True, lambda: True) == 'ended'
    assert len(canceled_at) == 1 and delay <= canceled_at[0] <= delay + 0.05


def test_a_stopped_first_move_is_not_repeated(executor):
    executor.node.estop_engaged = True
    calls = script(executor, ControllerNotConnected('stopped'))
    with pytest.raises(MovePlanError):
        asyncio.run(executor.move([0.0]))
    assert len(calls) == 1
