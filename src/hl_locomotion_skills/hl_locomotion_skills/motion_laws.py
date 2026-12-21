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
so the robot stops at its goal without overshoot. Poses are (x, y, yaw) in the map frame [m, rad].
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
