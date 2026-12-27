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
Motion laws of the locomotion skills, free of ROS.

Each law turns a measured pose of the robot into a body velocity, once per odometry message. The
planar base controller limits the acceleration; the laws slow down early enough for that limit,
so the robot stops at its goal without overshoot. A walking robot ignores such slow commands, so
WalkIn and WalkBack command one speed and stop early.
Poses are (x, y, yaw) in the map frame [m, rad].
"""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Limits:
    """Largest speeds of a skill, below the envelope of the planar base controller."""

    forward: float = 0.4        # m/s
    sideways: float = 0.15      # m/s
    turn: float = 0.5           # rad/s
    deceleration: float = 0.3   # m/s^2, for slowing down in front of a goal
    turn_deceleration: float = 0.6  # rad/s^2
    gain: float = 2.5           # 1/s, speed per remaining distance close to the goal


@dataclass(frozen=True)
class Tolerance:
    position: float = 0.03            # m
    heading: float = math.radians(2)  # rad


STOPPED = (0.0, 0.0, 0.0)
FUNNEL = 0.20                        # m; closer than this, the approach needs the alignment below
ALIGNED = (0.02, math.radians(3))    # m to the side, rad


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def slow_down(error, limit, deceleration, gain):
    """Return the speed towards a goal that still allows a stop at the goal."""
    speed = min(limit, gain * abs(error), math.sqrt(2.0 * deceleration * abs(error)))
    return math.copysign(speed, error)


def in_frame(origin, pose):
    """Return `pose` as seen from `origin`: (ahead, left, turn to the left)."""
    dx, dy = pose[0] - origin[0], pose[1] - origin[1]
    cos, sin = math.cos(origin[2]), math.sin(origin[2])
    return cos * dx + sin * dy, -sin * dx + cos * dy, wrap(pose[2] - origin[2])


def ahead_of(pose, distance):
    """Return the pose `distance` ahead of `pose`, with the same heading."""
    return (pose[0] + distance * math.cos(pose[2]), pose[1] + distance * math.sin(pose[2]),
            pose[2])


def reached(error, tolerance):
    return (math.hypot(error[0], error[1]) <= tolerance.position and
            abs(error[2]) <= tolerance.heading)


def shuffle(error, limits):
    """Walk in any direction and turn at the same time; for the last steps to a goal."""
    return (slow_down(error[0], limits.forward, limits.deceleration, limits.gain),
            slow_down(error[1], limits.sideways, limits.deceleration, limits.gain),
            slow_down(error[2], limits.turn, limits.turn_deceleration, limits.gain))


class Approach:
    """
    Step up to a target until it lies `standoff` ahead, facing `heading`.

    The target may move between steps, because the camera measures it again and again. Close to
    the furniture the robot first aligns itself and then moves on.
    """

    def __init__(self, heading, standoff, limits=Limits(forward=0.2, sideways=0.1, turn=0.4),
                 tolerance=Tolerance(0.005, math.radians(0.5))):
        self.heading = heading
        self.standoff = standoff
        self.limits = limits
        self.tolerance = tolerance

    def parking_pose(self, target):
        return ahead_of((target[0], target[1], self.heading), -self.standoff)

    def parking_error(self, pose, target):
        """Return what is left to walk, seen from the robot: (ahead, left, turn)."""
        return in_frame(pose, self.parking_pose(target))

    def step(self, pose, target):
        """Return (body velocity, done)."""
        error = self.parking_error(pose, target)
        if reached(error, self.tolerance):
            return STOPPED, True
        forward, left, turn = shuffle(error, self.limits)
        if abs(error[1]) > ALIGNED[0] or abs(error[2]) > ALIGNED[1]:
            forward = min(forward, slow_down(max(0.0, error[0] - FUNNEL), self.limits.forward,
                                             self.limits.deceleration, self.limits.gain))
        return (forward, left, turn), False


class Retreat:
    """Step straight back by a distance and keep the heading."""

    def __init__(self, start, distance, limits=Limits(forward=0.25), tolerance=Tolerance(0.01)):
        self.start = start
        self.goal = ahead_of(start, -distance)
        self.limits = limits
        self.tolerance = tolerance

    def walked(self, pose):
        return -in_frame(self.start, pose)[0]

    def step(self, pose):
        """Return (body velocity, done)."""
        error = in_frame(pose, self.goal)
        if reached(error, self.tolerance):
            return STOPPED, True
        return shuffle(error, self.limits), False


@dataclass(frozen=True)
class Gait:
    """
    How the walking policy answers commands (docs/performance/p4_approach.md).

    From a standstill it ignores small commands, so a walking law commands `speed` or nothing and
    reaches its goal by choosing when to stop.
    """

    speed: float = 0.2                 # m/s, forward and backward
    turn: float = 0.2                  # rad/s, turning on the spot
    coast: float = 0.05                # m, walked on after a forward walk; a first guess
    coast_back: float = 0.02           # m, the same backwards
    settle: float = 2.0                # s without a command before the robot stands


@dataclass(frozen=True)
class Window:
    """Parking errors that the pick and the place accept, in the frame of the parking pose."""

    short: float = 0.04                # m, stopped before the parking pose
    past: float = 0.02                 # m, walked past it
    side: float = 0.035                # m
    heading: float = math.radians(6)


RUN_UP = 0.5               # m of straight walk before the goal, to correct the side error
SHORTEST_WALK = 0.3        # m before the goal; shorter walks coast further and less evenly
SHORTEST_BACK = 0.15       # m; a shorter back-off only leans the pelvis and undoes itself
MAXIMUM_SLOPE = 0.25       # side error per distance that one walk still corrects
AIM = -0.01                # m, where a walk should end: the middle of the window
AIM_AT_SLOT = -0.03        # m, at the truck: past the pose, the pelvis meets a low deck
MAXIMUM_COAST = 0.15       # m, the largest coast that a walk is believed to have had
LOOKAHEAD = 0.25           # m, for steering back to the line through the goal
STEERING = 2.0             # rad/s per rad of heading error while walking
SIDE_GAIN = 1.0            # m/s of side step per m of side error while walking
MAXIMUM_STEER = 0.3        # rad/s
MAXIMUM_SIDE = 0.1         # m/s
TURN_FIRST = math.radians(15)      # a larger heading error is turned on the spot
STALL_TIME = 3.0           # s of walking
STALL_DISTANCE = 0.05      # m; a walking robot covers this in well under STALL_TIME


def clamp(value, limit):
    return max(-limit, min(limit, value))


class WalkIn:
    """
    Park a walking robot `standoff` in front of a target, facing `heading`.

    The robot walks straight in and stops early by the distance it coasts. A short step or turn
    only moves its pelvis, so it corrects a miss with a new walk. When it stands, the law accepts
    the pose, walks on, or backs off for a new run-up. The coast varies from walk to walk, so each
    measured coast moves the estimate only halfway.
    """

    def __init__(self, heading, standoff, gait=Gait(), window=Window()):
        self.heading = heading
        self.standoff = standoff
        self.gait = gait
        self.window = window
        self.phase = 'stand'
        self.since = None
        self.walks = 0
        self.back_to = -RUN_UP   # m, where a back-off ends
        self.coast = gait.coast
        self.aim = AIM
        self.stopped = None      # m, where the last walk command ended, until the robot stands

    def parking_pose(self, target):
        return ahead_of((target[0], target[1], self.heading), -self.standoff)

    def parking_error(self, pose, target):
        """Return what is left to walk, seen from the robot: (ahead, left, turn)."""
        return in_frame(pose, self.parking_pose(target))

    def remaining(self, pose, target):
        """Return (ahead, left) of where the current motion leads, seen from the robot."""
        ahead, left, _ = self.parking_error(pose, target)
        return (ahead + self.back_to, left) if self.phase == 'back' else (ahead, left)

    def step(self, pose, target, now):
        """Return (body velocity, done); `now` is the time [s] of the pose."""
        along, side, turn = in_frame(self.parking_pose(target), pose)
        gait, window = self.gait, self.window
        in_line = -window.short <= along <= window.past and abs(side) <= window.side
        if self.phase == 'stand':
            self.since = now if self.since is None else self.since
            if now - self.since < gait.settle:
                return STOPPED, False
            if self.stopped is not None:
                measured = max(0.0, min(MAXIMUM_COAST, along - self.stopped))
                self.coast = 0.5 * (self.coast + measured)
                self.stopped = None
            if in_line and abs(turn) <= window.heading:
                return STOPPED, True
            enough = along <= -SHORTEST_WALK and abs(side) <= -along * MAXIMUM_SLOPE
            if along <= -RUN_UP or enough:
                self.phase = 'walk'
                self.walks += 1
            else:
                self.phase = 'back'
                self.back_to = min(-RUN_UP, along - SHORTEST_BACK)
        if self.phase == 'back':
            if along > self.back_to:
                return (-gait.speed, clamp(-SIDE_GAIN * side, MAXIMUM_SIDE),
                        clamp(-STEERING * turn, MAXIMUM_STEER)), False
            return self._stop()
        # Walk towards the line through the goal, then along it.
        if along >= self.aim - self.coast:
            self.stopped = along
            return self._stop()
        error = wrap(math.atan2(-side, LOOKAHEAD) - turn)
        if abs(error) > TURN_FIRST:
            return (0.0, 0.0, math.copysign(gait.turn, error)), False
        return (gait.speed, clamp(-SIDE_GAIN * side, MAXIMUM_SIDE),
                clamp(STEERING * error, MAXIMUM_STEER)), False

    def _stop(self):
        self.phase, self.since = 'stand', None
        return STOPPED, False


class Stall:
    """Tell when a walking robot stays in place although it is told to walk."""

    def __init__(self, time=STALL_TIME, distance=STALL_DISTANCE):
        self.time = time
        self.distance = distance
        self.since = self.start = None
        self.ahead = 0.0         # the direction of the walk that is being watched

    def update(self, pose, velocity, now):
        """Return True when the robot has not left its place for `time` seconds of walking."""
        ahead = math.copysign(1.0, velocity[0]) if velocity[0] else 0.0
        if not ahead:            # it stands or turns on the spot, so it may stay
            self.ahead = 0.0
            return False
        if ahead != self.ahead or math.dist(pose[:2], self.start) > self.distance:
            self.since, self.start, self.ahead = now, pose[:2], ahead
        return now - self.since > self.time


class WalkBack:
    """Walk a walking robot straight back by a distance and keep the heading."""

    def __init__(self, start, distance, gait=Gait()):
        self.start = start
        self.goal = ahead_of(start, -distance)
        self.distance = distance
        self.gait = gait
        self.reached = False

    def walked(self, pose):
        return -in_frame(self.start, pose)[0]

    def step(self, pose):
        """Return (body velocity, done)."""
        self.reached = self.reached or self.walked(pose) >= self.distance - self.gait.coast_back
        if self.reached:
            return STOPPED, True
        _, side, turn = in_frame(self.start, pose)
        return (-self.gait.speed, clamp(-SIDE_GAIN * side, MAXIMUM_SIDE),
                clamp(-STEERING * turn, MAXIMUM_STEER)), False
