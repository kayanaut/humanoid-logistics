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
"""Tests of the planar odometry: frames, heading and velocity directions."""

import math

from hl_state_estimation.planar import base_state
import pytest


def test_pose_passes_through_and_the_heading_wraps():
    pose, _ = base_state([1.0, -2.0, 3.0 * math.pi + 0.1], [0.0, 0.0, 0.0])
    assert pose == pytest.approx((1.0, -2.0, -math.pi + 0.1))


@pytest.mark.parametrize('yaw', [0.0, math.pi / 2.0, -2.5])
def test_velocity_is_in_the_body_frame(yaw):
    """A robot that walks forward at 0.4 m/s reports 0.4 m/s along x at every heading."""
    joints = [0.4 * math.cos(yaw), 0.4 * math.sin(yaw), 0.3]
    _, velocity = base_state([0.0, 0.0, yaw], joints)
    assert velocity == pytest.approx((0.4, 0.0, 0.3))


def test_a_sidestep_to_the_left_is_positive_y():
    _, velocity = base_state([0.0, 0.0, math.pi / 2.0], [-0.2, 0.0, 0.0])
    assert velocity == pytest.approx((0.0, 0.2, 0.0))
