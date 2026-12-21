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

"""Small, dependency-free helpers for stance-foot planar odometry."""

import math


def rotate(q, vector):
    """Rotate a 3-vector by a ROS-order quaternion (x, y, z, w)."""
    x, y, z, w = q
    vx, vy, vz = vector
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (vx + w * tx + y * tz - z * ty,
            vy + w * ty + z * tx - x * tz,
            vz + w * tz + x * ty - y * tx)


def stance_velocity(previous, current, dt, angular_velocity):
    """Estimate pelvis-frame velocity from a foot assumed fixed in the world."""
    if not math.isfinite(dt) or dt <= 1.0e-5:
        return None
    derivative = tuple((current[index] - previous[index]) / dt for index in range(3))
    wx, wy, wz = angular_velocity
    px, py, pz = tuple((previous[index] + current[index]) * 0.5 for index in range(3))
    return (-derivative[0] - (wy * pz - wz * py),
            -derivative[1] - (wz * px - wx * pz),
            -derivative[2] - (wx * py - wy * px))


def world_to_body_xy(velocity_pelvis, orientation):
    """Rotate pelvis-frame velocity into the yaw-aligned base_footprint frame."""
    world = rotate(orientation, velocity_pelvis)
    x, y, z, w = orientation
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    c, s = math.cos(yaw), math.sin(yaw)
    return c * world[0] + s * world[1], -s * world[0] + c * world[1]


def planar_twist_covariance(variance_x=0.04, variance_y=0.04):
    """Return a valid 6x6 twist covariance for measured planar x and y velocity."""
    diagonal = (variance_x, variance_y, 1.0e6, 1.0e6, 1.0e6, 1.0e6)
    covariance = [0.0] * 36
    for axis, variance in enumerate(diagonal):
        covariance[axis * 6 + axis] = variance
    return covariance
