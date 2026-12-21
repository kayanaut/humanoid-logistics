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
"""Odometry of the planar base from its virtual joints, free of ROS."""

import math


def base_state(positions, velocities):
    """
    Return ((x, y, yaw), (vx, vy, yaw rate)) from the joint values of the virtual base.

    The pose is in the odom frame [m, rad]. The velocity is in the body frame [m/s, rad/s], as
    nav_msgs/Odometry defines it, while the x and y joints move along the odom axes.
    """
    x, y, yaw = positions
    vx, vy, rate = velocities
    cos, sin = math.cos(yaw), math.sin(yaw)
    heading = math.atan2(math.sin(yaw), math.cos(yaw))
    return (x, y, heading), (cos * vx + sin * vy, -sin * vx + cos * vy, rate)
