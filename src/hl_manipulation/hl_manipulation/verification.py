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
"""Checks that the box is held or placed, on simulator ground truth (is_holding, is_placed)."""

import math
import time

import numpy as np
import rclpy

from .deadline import Deadline
from .geometry import quat_matrix, wrap, yaw

MINIMUM_HOLD_CLEARANCE = 0.02  # m above the measured grasp height before carrying
HOLD_TIME = 2.0                # s of simulation time
PLACED_POSITION = 0.03         # m
PLACED_YAW = 5.0               # degrees
PLACED_TILT = 10.0             # degrees
PLACED_TIME = 0.25             # s of simulation time


def pose_errors(actual, expected):
    """Return the position error [m], yaw error [degrees] and tilt [degrees] of a box."""
    error = np.array([actual.position.x - expected.position.x,
                      actual.position.y - expected.position.y,
                      actual.position.z - expected.position.z])
    yaw_error = abs(wrap(yaw(actual.orientation) - yaw(expected.orientation)))
    tilt = math.acos(np.clip(quat_matrix(actual.orientation)[2, 2], -1., 1.))
    return np.linalg.norm(error), math.degrees(yaw_error), math.degrees(tilt)


def pose_matches(actual, expected):
    """Return True when the box stands at its target, within the placement limits."""
    if actual is None:
        return False
    position, yaw_error, tilt = pose_errors(actual, expected)
    return (position <= PLACED_POSITION and yaw_error <= PLACED_YAW and tilt <= PLACED_TILT)


def verify_holding(node, initial_z, timeout=8.0, lost=lambda: False):
    """Return once the box has stayed lifted for HOLD_TIME; raise when it does not."""
    deadline = Deadline(node.get_clock(), timeout)
    above_since = None
    previous = node.box_pose
    maximum_z = float('-inf')
    while rclpy.ok():
        if lost():
            raise RuntimeError('is_holding failed: the box left the hands')
        if deadline.expired():
            raise RuntimeError(
                f'is_holding failed: box reached {maximum_z:.3f} m; '
                f'needed {initial_z + MINIMUM_HOLD_CLEARANCE:.3f} m for 2 s')
        pose = node.box_pose
        if pose is None or pose is previous:
            time.sleep(0.01)
            continue
        previous = pose
        maximum_z = max(maximum_z, float(pose.position.z))
        if pose.position.z >= initial_z + MINIMUM_HOLD_CLEARANCE:
            now = node.get_clock().now().nanoseconds
            if above_since is None:
                above_since = now
            elif now - above_since >= HOLD_TIME * 1e9:
                return
        else:
            above_since = None
        time.sleep(0.05)
    raise RuntimeError('ROS shut down while checking is_holding')


def verify_placed(node, expected, timeout=15.0):
    """Return once the box has settled at its target for PLACED_TIME; raise when it does not."""
    deadline = Deadline(node.get_clock(), timeout)
    previous = node.box_pose
    settled_since = None
    while rclpy.ok() and not deadline.expired():
        pose = node.box_pose
        if pose is not None and pose is not previous:
            previous = pose
            if pose_matches(pose, expected):
                now = node.get_clock().now().nanoseconds
                if settled_since is None:
                    settled_since = now
                elif now - settled_since >= PLACED_TIME * 1e9:
                    position, yaw_error, tilt = pose_errors(pose, expected)
                    node.get_logger().info(
                        f'P1_PLACED error_m={position} yaw_deg={yaw_error} tilt_deg={tilt}')
                    return
            else:
                settled_since = None
        time.sleep(0.05)
    actual = node.box_pose
    if actual is None:
        raise RuntimeError('is_placed failed: ground-truth box pose disappeared')
    position, yaw_error, tilt = pose_errors(actual, expected)
    raise RuntimeError(
        f'is_placed failed: final position error {position:.3f} m, '
        f'yaw error {yaw_error:.1f} degrees, tilt {tilt:.1f} degrees')
