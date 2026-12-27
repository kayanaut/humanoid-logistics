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
    AIM_AT_SLOT, Approach, Gait, in_frame, Limits, Retreat, slow_down, Stall, WalkBack, WalkIn,
    Window, wrap)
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


class Walker:
    """
    The walking robot, roughly as measured: it starts late and coasts after a forward walk.

    Commands of 0.15 m/s or less do nothing from a standstill.
    """

    def __init__(self, x=0.0, y=0.0, yaw=0.0, coast=0.05):
        self.pose = (x, y, yaw)
        self.coast = coast
        self.held = 0.0          # s for which the present motion has been commanded
        self.coasting = 0.0      # m left to coast
        self.commands = []

    def move(self, command):
        vx, vy, wz = command
        self.commands.append(command)
        walking = self.held > 0.0
        moving = walking or abs(vx) > 0.15 or abs(vy) > 0.15 or abs(wz) > 0.15
        moving = moving and command != (0.0, 0.0, 0.0)
        self.held = self.held + DT if moving else 0.0
        forward = side = turn = 0.0
        if self.held > 0.25:
            forward, side, turn = 0.75 * vx, 0.5 * vy, wz
            self.coasting = self.coast if vx > 0.0 else 0.0
        elif not moving and self.coasting > 0.0:
            forward = 0.3
            self.coasting -= forward * DT
        x, y, yaw = self.pose
        self.pose = (x + DT * (forward * math.cos(yaw) - side * math.sin(yaw)),
                     y + DT * (forward * math.sin(yaw) + side * math.cos(yaw)), yaw + DT * turn)


def park(start, coast=0.05, aim=None):
    """Run WalkIn to a parking pose at the origin; return the law, the robot and whether done."""
    law = WalkIn(0.0, 0.3)
    law.aim = law.aim if aim is None else aim
    robot = Walker(*start, coast=coast)
    for tick in range(int(90.0 / DT)):
        command, done = law.step(robot.pose, (0.3, 0.0), tick * DT)
        if done:
            return law, robot, True
        robot.move(command)
    return law, robot, False


@pytest.mark.parametrize('start', [
    (-0.6, 0.0, 0.0), (-0.3, 0.1, 0.0), (-0.4, -0.12, 0.2), (-0.1, 0.05, -0.15),
    (0.1, 0.0, 0.0), (-0.05, -0.15, 0.0), (0.0, 0.0, 0.2), (-1.0, 0.2, -0.5)])
def test_a_walking_robot_parks_inside_the_window(start):
    _, robot, done = park(start)
    along, side, turn = in_frame((0.0, 0.0, 0.0), robot.pose)
    window = Window()
    assert done, (along, side, turn)
    assert -window.short <= along <= window.past
    assert abs(side) <= window.side
    assert abs(turn) <= window.heading


def test_a_walking_law_commands_full_speed_or_nothing_along_the_heading():
    _, robot, _ = park((-0.6, 0.1, 0.1))
    assert {command[0] for command in robot.commands} <= {-Gait().speed, 0.0, Gait().speed}


@pytest.mark.parametrize('coast', [0.0, 0.02, 0.05, 0.08, 0.12])
def test_three_walks_at_most_park_whatever_the_robot_coasts(coast):
    law, robot, done = park((-0.6, 0.0, 0.0), coast)
    assert done and law.walks <= 3, (law.walks, law.coast, robot.pose)
    assert -Window().short <= robot.pose[0] <= Window().past


def test_at_the_truck_a_walk_ends_shorter_than_in_the_middle_of_the_window():
    _, middle, _ = park((-0.6, 0.0, 0.0))
    law, short, done = park((-0.6, 0.0, 0.0), aim=AIM_AT_SLOT)
    assert done and law.walks == 1
    assert short.pose[0] == pytest.approx(AIM_AT_SLOT, abs=0.008)
    assert middle.pose[0] - short.pose[0] == pytest.approx(0.02, abs=0.008)


def test_a_heading_error_at_the_goal_takes_a_new_run_up():
    law, robot, done = park((-0.01, 0.0, math.radians(8)))
    assert done and law.walks == 1
    assert min(command[0] for command in robot.commands) == -Gait().speed
    assert abs(robot.pose[2]) <= Window().heading


def test_a_parked_robot_does_not_move():
    law, robot, done = park((-0.01, 0.01, 0.02))
    assert done and set(robot.commands) == {(0.0, 0.0, 0.0)}


def test_a_walking_retreat_stops_at_its_distance_and_stays_stopped():
    law = WalkBack((0.0, 0.0, 0.0), 0.5)
    robot = Walker()
    for _ in range(int(20.0 / DT)):
        command, done = law.step(robot.pose)
        robot.move(command)
    assert done
    assert law.walked(robot.pose) == pytest.approx(0.5, abs=0.04)
    assert law.step((robot.pose[0] + 0.05, 0.0, 0.0)) == ((0.0, 0.0, 0.0), True)


def test_a_back_off_is_a_real_walk_and_not_a_lean():
    # 3 mm short of the run-up and too far to the side for one walk: the lean alone used to end it.
    law = WalkIn(0.0, 0.3)
    start = (-0.497, 0.13, 0.0)
    for tick in range(int(3.0 / DT)):
        command, _ = law.step(start, (0.3, 0.0), tick * DT)
    assert command[0] == -Gait().speed
    leaned = (-0.502, 0.13, 0.0)     # past the run-up, but by the lean alone
    assert law.step(leaned, (0.3, 0.0), 3.0)[0][0] == -Gait().speed
    assert law.step((-0.66, 0.02, 0.0), (0.3, 0.0), 4.0)[0] == (0.0, 0.0, 0.0)


@pytest.mark.parametrize('speed', [0.2, -0.2])
def test_a_walk_that_does_not_move_the_robot_is_a_stall(speed):
    stall = Stall(time=3.0, distance=0.05)
    command = (speed, 0.0, 0.0)
    stalled = [stall.update((1.0, 2.0, 0.0), command, tick * DT) for tick in range(int(5.0 / DT))]
    assert stalled.index(True) * DT == pytest.approx(3.0, abs=2 * DT)


def test_walking_standing_or_turning_is_no_stall():
    stall = Stall(time=3.0, distance=0.05)
    assert not any(stall.update((0.1 * tick * DT, 0.0, 0.0), (0.2, 0.0, 0.0), tick * DT)
                   for tick in range(int(10.0 / DT)))
    for command in ((0.0, 0.0, 0.0), (0.0, 0.0, 0.2)):
        assert not any(stall.update((1.0, 0.0, 0.0), command, 10.0 + tick * DT)
                       for tick in range(int(10.0 / DT)))
