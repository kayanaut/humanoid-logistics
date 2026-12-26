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
"""Conversions between ROS poses, rotation matrices and pinocchio transforms."""

import math

import numpy as np
import pinocchio as pin


def quat_matrix(q):
    """Return the rotation matrix of a quaternion message."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def matrix_quat(rotation):
    """Return xyzw from a rotation matrix, including near-180 degree rotations."""
    m = np.asarray(rotation, float)
    trace = float(np.trace(m))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        q = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s,
             (m[1, 0] - m[0, 1]) / s, 0.25 * s]
    else:
        i = int(np.argmax(np.diag(m)))
        if i == 0:
            s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
            q = [0.25 * s, (m[0, 1] + m[1, 0]) / s,
                 (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s]
        elif i == 1:
            s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
            q = [(m[0, 1] + m[1, 0]) / s, 0.25 * s,
                 (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s]
        else:
            s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
            q = [(m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s,
                 0.25 * s, (m[1, 0] - m[0, 1]) / s]
    return np.asarray(q, float) / np.linalg.norm(q)


def pose_se3(pose):
    """Return the transform of a Pose message."""
    return pin.SE3(quat_matrix(pose.orientation),
                   np.array([pose.position.x, pose.position.y, pose.position.z], float))


def transform_se3(transform):
    """Return the transform of a Transform message."""
    t = transform.translation
    return pin.SE3(quat_matrix(transform.rotation), np.array([t.x, t.y, t.z], float))


def as_seen_by_robot(believed_base, true_base, true_pose):
    """
    Express a pose from simulator truth in the map as the robot believes it.

    The pose keeps its place relative to the robot, as if an exact sensor on the robot measured it.
    An error of the localization then moves the box together with every goal of the robot.
    """
    return believed_base * true_base.inverse() * true_pose


def fill_pose(dst, transform):
    """Write a transform into a Pose message."""
    dst.position.x, dst.position.y, dst.position.z = map(float, transform.translation)
    q = matrix_quat(transform.rotation)
    dst.orientation.x, dst.orientation.y, dst.orientation.z, dst.orientation.w = map(float, q)


def wrap(angle):
    """Return the same angle within +-pi."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw(q):
    """Return the heading of a quaternion message."""
    return math.atan2(2.0 * (q.w*q.z + q.x*q.y), 1.0 - 2.0 * (q.y*q.y + q.z*q.z))
