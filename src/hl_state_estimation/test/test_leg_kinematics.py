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
    chain_position, parse_chain, planar_twist_covariance, stance_velocity, world_to_body_xy)
import pytest

# A two-joint leg: hip pitch about y, then a 0.4 m thigh to a knee about y, then a 0.4 m shin.
LEG_URDF = """<robot name="leg">
  <link name="pelvis"/><link name="thigh"/><link name="shin"/><link name="foot"/>
  <joint name="hip" type="revolute"><parent link="pelvis"/><child link="thigh"/>
    <origin xyz="0 0.1 0" rpy="0 0 0"/><axis xyz="0 1 0"/></joint>
  <joint name="knee" type="revolute"><parent link="thigh"/><child link="shin"/>
    <origin xyz="0 0 -0.4"/><axis xyz="0 1 0"/></joint>
  <joint name="ankle_fixed" type="fixed"><parent link="shin"/><child link="foot"/>
    <origin xyz="0 0 -0.4"/></joint>
</robot>"""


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


def test_straight_leg_puts_the_foot_below_the_hip():
    chain = parse_chain(LEG_URDF, 'foot')
    foot = chain_position(chain, {'hip': 0.0, 'knee': 0.0})
    assert foot == pytest.approx((0.0, 0.1, -0.8))


def test_bent_leg_follows_both_joint_angles():
    chain = parse_chain(LEG_URDF, 'foot')
    hip, knee = 0.3, -0.6
    foot = chain_position(chain, {'hip': hip, 'knee': knee})
    # Rotation about +y maps the downward link (0, 0, -l) to (-l sin a, 0, -l cos a).
    expected_x = -0.4 * math.sin(hip) - 0.4 * math.sin(hip + knee)
    expected_z = -0.4 * math.cos(hip) - 0.4 * math.cos(hip + knee)
    assert foot == pytest.approx((expected_x, 0.1, expected_z))


def test_chain_rejects_a_link_outside_the_tree():
    with pytest.raises(ValueError):
        parse_chain(LEG_URDF, 'hand')


def test_missing_joint_angle_raises_key_error():
    chain = parse_chain(LEG_URDF, 'foot')
    with pytest.raises(KeyError):
        chain_position(chain, {'hip': 0.0})
