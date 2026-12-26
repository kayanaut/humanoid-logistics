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
    chain_position, parse_chain, parse_contacts, pelvis_height, planar_twist_covariance,
    stance_velocity, standing_foot, world_to_body_xy)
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


FOOT_URDF = LEG_URDF.replace(
    '<link name="foot"/>',
    '<link name="foot">'
    '<collision><origin xyz="-0.05 0 -0.03"/><geometry><sphere radius="0.005"/></geometry>'
    '</collision>'
    '<collision><origin xyz="0.12 0 -0.03"/><geometry><sphere radius="0.005"/></geometry>'
    '</collision></link>')
LEVEL = (0.0, 0.0, 0.0, 1.0)


def feet():
    return [(parse_chain(FOOT_URDF, 'foot'), parse_contacts(FOOT_URDF, 'foot'))]


def test_straight_leg_puts_the_pelvis_one_leg_and_one_sole_above_the_floor():
    height = pelvis_height(feet(), {'hip': 0.0, 'knee': 0.0}, LEVEL)

    assert math.isclose(height, 0.835, abs_tol=1.0e-12)


def test_bent_knees_lower_the_pelvis():
    # The hip and knee cancel, so the sole stays flat.
    bent = pelvis_height(feet(), {'hip': -0.5, 'knee': 0.5}, LEVEL)

    assert bent < pelvis_height(feet(), {'hip': 0.0, 'knee': 0.0}, LEVEL) - 0.02


def test_pelvis_height_ignores_yaw_and_follows_pitch():
    joints = {'hip': 0.0, 'knee': 0.0}
    yawed = (0.0, 0.0, math.sin(0.5), math.cos(0.5))
    pitched = (0.0, math.sin(0.05), 0.0, math.cos(0.05))

    assert math.isclose(pelvis_height(feet(), joints, yawed), 0.835, abs_tol=1.0e-12)
    # Pitched forward, the toe sphere is the lowest point: x sin(p) + z cos(p) + radius.
    expected = 0.12 * math.sin(0.1) + 0.83 * math.cos(0.1) + 0.005
    assert math.isclose(pelvis_height(feet(), joints, pitched), expected, abs_tol=1.0e-12)


def test_the_stance_foot_sets_the_height_while_the_other_swings():
    stance = feet()[0]
    swing_urdf = FOOT_URDF.replace('name="hip"', 'name="hip2"').replace(
        'name="knee" ', 'name="knee2" ')
    swing = (parse_chain(swing_urdf, 'foot'), parse_contacts(swing_urdf, 'foot'))
    joints = {'hip': 0.0, 'knee': 0.0, 'hip2': -0.5, 'knee2': 1.0}

    height = pelvis_height([stance, swing], joints, LEVEL)

    assert math.isclose(height, 0.835, abs_tol=1.0e-12)


def test_a_foot_without_contact_spheres_is_rejected():
    with pytest.raises(ValueError):
        parse_contacts(LEG_URDF, 'foot')


STILL = (0.3, 0.0, 0.0)      # the pelvis velocity that a standing foot gives
SWING = (-0.3, 0.0, 0.05)    # a swinging foot moves forward, so it gives the opposite


def test_a_low_swinging_foot_does_not_count_beside_the_standing_one():
    side = standing_foot({'left': -0.77, 'right': -0.76}, {'left': STILL, 'right': SWING},
                         0.035, 0.18)
    assert side == 'left'


def test_the_higher_foot_stands_in_while_the_lowest_one_moves_vertically():
    landing = (0.0, 0.0, 0.4)
    heights = {'left': -0.77, 'right': -0.76}
    assert standing_foot(heights, {'left': landing, 'right': STILL}, 0.035, 0.18) == 'right'


def test_no_foot_counts_when_the_slow_one_is_high_up():
    landing = (0.0, 0.0, 0.4)
    heights = {'left': -0.77, 'right': -0.70}
    assert standing_foot(heights, {'left': landing, 'right': STILL}, 0.035, 0.18) is None
    assert standing_foot(heights, {}, 0.035, 0.18) is None
