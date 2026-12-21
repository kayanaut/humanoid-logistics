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
Tests of the motion laws against a base with the limits of the planar base controller.

The simulated base moves with limited speed and acceleration and reacts 40 ms late, which covers
the odometry period and the message delays.
"""

from collections import deque
import math

from hl_locomotion_skills.motion_laws import (
    Approach, Limits, Retreat, slow_down, wrap)
import pytest

DT = 0.01                            # s, the odometry period
DELAY = 4                            # periods
SPEED = (0.5, 0.2, 0.6)              # hl_control/config/controllers_planar.yaml
ACCELERATION = (0.5, 0.4, 1.0)


class Base:
    """The planar base: limited speed and acceleration, and a late reaction."""

    def __init__(self, x=0.0, y=0.0, yaw=0.0):
        self.pose = (x, y, yaw)
        self.velocity = [0.0, 0.0, 0.0]
        self.commands = deque([(0.0, 0.0, 0.0)] * DELAY)
        self.path = [self.pose]

    def move(self, command):
        self.commands.append(command)
        for axis, target in enumerate(self.commands.popleft()):
            target = max(-SPEED[axis], min(SPEED[axis], target))
            change = ACCELERATION[axis] * DT
            self.velocity[axis] += max(-change, min(change, target - self.velocity[axis]))
        x, y, yaw = self.pose
        vx, vy, rate = self.velocity
        self.pose = (x + DT * (vx * math.cos(yaw) - vy * math.sin(yaw)),
                     y + DT * (vx * math.sin(yaw) + vy * math.cos(yaw)), yaw + DT * rate)
        self.path.append(self.pose)

    def run(self, step, seconds=60.0):
        """Return the time until the law is done and the base stands."""
        for tick in range(int(seconds / DT)):
            command, done = step(self.pose)
            if done and max(map(abs, self.velocity)) < 0.005:
                return tick * DT
            self.move(command)
        raise AssertionError(f'not done after {seconds} s at {self.pose}')


@pytest.mark.parametrize('start', [
    (-0.5, 0.0, 0.0), (-0.5, 0.08, 0.1), (-0.4, -0.10, -0.15)])
def test_approach_parks_within_5_mm_and_never_too_close(start):
    base, law, target = Base(*start), Approach(0.0, 0.33), (0.33, 0.0)
    base.run(lambda pose: law.step(pose, target))
    ahead, left, turn = law.parking_error(base.pose, target)
    assert math.hypot(ahead, left) <= 0.005
    assert abs(turn) <= math.radians(0.5)
    assert max(x for x, _, _ in base.path) < 0.006


def test_approach_aligns_before_it_comes_close():
    """Until it is centred and square, the robot stays 0.2 m away from its parking pose."""
    base, law, target = Base(-0.5, 0.15, 0.25), Approach(0.0, 0.33), (0.33, 0.0)
    base.run(lambda pose: law.step(pose, target))
    for x, y, yaw in base.path:
        if x > -0.15:
            assert abs(y) < 0.03 and abs(yaw) < math.radians(4.0)


def test_approach_follows_a_target_that_the_camera_corrects():
    base, law = Base(-0.5), Approach(0.0, 0.33)
    ticks = []

    def step(pose):
        ticks.append(pose)
        return law.step(pose, (0.33, 0.0) if len(ticks) < 150 else (0.35, 0.03))
    base.run(step)
    assert base.pose[0] == pytest.approx(0.02, abs=0.005)
    assert base.pose[1] == pytest.approx(0.03, abs=0.005)


def test_approach_uses_the_heading_of_the_furniture():
    base, target = Base(1.0, 1.6, 1.5), (1.0, 2.4)
    law = Approach(math.pi / 2.0, 0.35)
    base.run(lambda pose: law.step(pose, target))
    assert base.pose == pytest.approx((1.0, 2.05, math.pi / 2.0), abs=0.009)


def test_retreat_steps_straight_back():
    base = Base(1.0, 2.0, math.pi / 2.0)
    law = Retreat(base.pose, 0.5)
    base.run(law.step)
    assert law.walked(base.pose) == pytest.approx(0.5, abs=0.01)
    assert base.pose[0] == pytest.approx(1.0, abs=0.01)
    assert base.pose[2] == pytest.approx(math.pi / 2.0, abs=math.radians(2.0))


def test_speed_allows_a_stop_at_the_goal():
    limits = Limits()
    for error in (-2.0, -0.1, 0.0, 0.001, 0.05, 1.0):
        speed = slow_down(error, limits.forward, limits.deceleration, limits.gain)
        assert abs(speed) <= limits.forward
        assert speed ** 2 / (2.0 * limits.deceleration) <= abs(error) + 1e-12
        assert speed * error >= 0.0


def test_wrap():
    assert wrap(math.pi + 0.1) == pytest.approx(0.1 - math.pi)
