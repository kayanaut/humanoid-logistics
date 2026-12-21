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

import math

from hl_state_estimation.leg_kinematics import (
    planar_twist_covariance, stance_velocity, world_to_body_xy)


def test_stance_foot_translation_recovers_body_velocity():
    velocity = stance_velocity((0.0, 0.0, 0.0), (-0.1, 0.0, 0.0), 0.1,
                               (0.0, 0.0, 0.0))
    assert velocity == (1.0, -0.0, -0.0)


def test_stance_foot_rotation_compensates_imu_rate():
    angle = 0.1
    velocity = stance_velocity((1.0, 0.0, 0.0),
                               (math.cos(angle), -math.sin(angle), 0.0), 0.1,
                               (0.0, 0.0, 1.0))
    assert math.hypot(velocity[0], velocity[1]) < 0.01


def test_pelvis_velocity_is_rotated_to_yaw_aligned_base():
    half_yaw = math.pi / 4.0
    orientation = (0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw))
    velocity = world_to_body_xy((1.0, 0.0, 0.0), orientation)
    assert math.isclose(velocity[0], 1.0, abs_tol=1.0e-12)
    assert math.isclose(velocity[1], 0.0, abs_tol=1.0e-12)


def test_planar_twist_covariance_uses_valid_six_axis_indices():
    covariance = planar_twist_covariance()

    assert len(covariance) == 36
    assert covariance[0] == 0.04
    assert covariance[7] == 0.04
    assert [covariance[index * 6 + index] for index in range(2, 6)] == [1.0e6] * 4
