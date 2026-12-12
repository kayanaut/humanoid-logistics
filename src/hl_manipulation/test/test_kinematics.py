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
"""Palm frames, IK and squeeze geometry, and the reach that the P1 cell ranges rely on."""

import itertools
import math
import pathlib
import sys

import numpy as np
import pinocchio as pin
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

import cell_fixtures as fx  # noqa: E402, I100
from hl_manipulation.kinematics import palm_targets, UPPER_BODY_JOINTS  # noqa: E402, I100

PICK_STAGES = {
    'above': {'standoff': 0.08, 'lift': 0.12},
    'pre_grasp': {'standoff': 0.05},
    'contact': {'contact_offset': 0.0},
}
# Placing ends with a small opening and a lift: a wide opening would push the left hand into
# the table corner, which lies 0.1 m or less beyond the box.
PLACE_STAGES = {'above': {'lift': 0.05}, 'contact': {}, 'release': {'standoff': 0.03},
                'retreat': {'standoff': 0.03, 'lift': 0.10}}


@pytest.fixture(scope='module')
def kin():
    return fx.upper_body_kinematics()


@pytest.fixture(scope='module')
def q_stand(kin):
    return kin.vector(fx.posture('stand'))


@pytest.fixture(scope='module')
def cell():
    from hl_gazebo import scenario
    return scenario.load_config('p1_cell')


def test_palm_normals_point_to_the_midline_in_stand(kin, q_stand):
    palms = kin.palms(q_stand)
    assert palms['left'].rotation[1, 2] < -0.5
    assert palms['right'].rotation[1, 2] > 0.5
    assert palms['left'].translation[1] > palms['right'].translation[1]


def test_ik_recovers_poses_from_its_own_forward_kinematics(kin, q_stand):
    rng = np.random.default_rng(3)
    for _ in range(20):
        q_goal = np.clip(q_stand + rng.uniform(-0.3, 0.3, q_stand.size),
                         kin.lower + 0.05, kin.upper - 0.05)
        q_goal[0] = 0.0
        result = kin.ik(kin.palms(q_goal), q_stand, free_normal_roll=False)
        assert result.success, result
        for side, pose in kin.palms(result.q).items():
            assert np.linalg.norm(pose.translation - kin.palms(q_goal)[side].translation) < 0.004


def test_palm_targets_face_each_other_across_the_squeezed_width():
    box = pin.SE3(pin.rpy.rpyToMatrix(0.0, 0.0, 0.2), np.array([0.3, 0.0, 0.1]))
    size = np.array([0.20, 0.30, 0.20])
    targets = palm_targets(box, size, standoff=0.05)
    left, right = targets['left'], targets['right']
    assert np.linalg.norm(left.translation - right.translation) == pytest.approx(0.30 + 0.10)
    assert left.rotation[:, 2] @ right.rotation[:, 2] == pytest.approx(-1.0)
    assert left.translation[1] > right.translation[1]
    assert left.rotation[0, 0] > 0.9  # fingers point away from the robot


def test_heading_selects_the_faces_beside_a_turned_torso():
    box = pin.SE3(pin.rpy.rpyToMatrix(0.0, 0.0, -math.pi / 2), np.array([-0.06, -0.30, 0.0]))
    size = np.array([0.20, 0.30, 0.20])
    targets = palm_targets(box, size, heading=-math.pi / 2)
    # Facing -y, the torso's left is +x: the palms squeeze the 0.30 m width along x.
    assert targets['left'].translation[0] == pytest.approx(-0.06 + 0.15)
    assert targets['right'].translation[0] == pytest.approx(-0.06 - 0.15)
    assert targets['left'].rotation[1, 0] == pytest.approx(-1.0)


def corners(interval):
    return (interval[0], interval[1])


def test_every_corner_of_the_pick_range_is_reachable(kin, q_stand, cell):
    config, boxes = cell
    box = config['box']
    failures = []
    q_spawn = kin.vector(fx.posture(config['robot_posture']))
    for top, kind, x, y, yaw in itertools.product(
            corners(config['table']['top_height']), box['types'], corners(box['x']),
            corners(box['y']), corners(box['yaw'])):
        size = np.array(boxes['types'][kind]['size'])
        pose = fx.to_pelvis([x, y, top + size[2] / 2.0, math.radians(yaw)])
        for stage, offsets in PICK_STAGES.items():
            if not kin.ik(palm_targets(pose, size, **offsets), q_spawn).success:
                failures.append((top, kind, x, y, yaw, stage))
    assert not failures


def test_every_slot_is_reachable_with_the_waist(kin, q_stand, cell):
    config, boxes = cell
    shelf = config['shelf']
    failures = []
    for top, kind, slot in itertools.product(
            corners(shelf['top_height']), config['box']['types'], shelf['slots']):
        size = np.array(boxes['types'][kind]['size'])
        heading = math.atan2(slot['y'], slot['x'])
        pose = fx.to_pelvis([slot['x'], slot['y'], top + size[2] / 2.0,
                             math.radians(shelf['slot_yaw'])])
        q0 = q_stand.copy()
        q0[UPPER_BODY_JOINTS.index('waist_yaw_joint')] = heading
        for stage, offsets in PLACE_STAGES.items():
            targets = palm_targets(pose, size, heading=heading, **offsets)
            if not kin.ik(targets, q0, use_waist=True).success:
                failures.append((top, kind, slot, stage))
    assert not failures


def test_seeded_assisted_pick_and_place_uses_the_cell_ranges(kin, cell):
    """The assisted sequence reaches 20 random box seeds on the shelf."""
    from hl_gazebo import scenario

    config, boxes = cell
    home = kin.vector(fx.posture('home'))
    failures = []
    for seed in range(20):
        for shelf_top in config['shelf']['top_height']:
            record = scenario.sample(seed, cell)
            record.shelf_top = shelf_top
            record.slot_pose[2] = round(shelf_top + record.box.size[2] / 2.0, 4)
            size = np.array(record.box.size)
            pick_pose = fx.to_pelvis(record.box.pose)
            q = home.copy()
            pick_stages = [
                ('above', {'standoff': 0.08, 'lift': 0.12}, 0.0),
                ('pre_grasp', {'standoff': 0.05}, 0.0),
                ('contact', {}, 0.0),
            ]
            for stage, offsets, contact_offset in pick_stages:
                targets = palm_targets(pick_pose, size, contact_offset=contact_offset, **offsets)
                result = kin.ik(targets, q, free_normal_roll=False)
                if not result.success:
                    failures.append((seed, shelf_top, f'pick_{stage}', result.position_error))
                    break
                q = result.q
            else:
                grasp_box_in_palm = {
                    side: kin.palms(q)[side].inverse() * pick_pose
                    for side in ('left', 'right')
                }
                lifted_pose = pick_pose.copy()
                lifted_pose.translation[2] += 0.10
                targets = {
                    side: lifted_pose * grasp_box_in_palm[side].inverse()
                    for side in ('left', 'right')
                }
                result = kin.ik(targets, q, use_waist=True, free_normal_roll=False)
                if not result.success:
                    failures.append((seed, shelf_top, 'lift', result.position_error))
                    continue
                q = result.q
                place_pose = fx.to_pelvis([
                    *record.slot_pose[:3], math.radians(config['shelf']['slot_yaw'])])
                place_stages = [('carry', 0.08), ('above_slot', 0.06), ('lower', 0.0)]
                for name, lift in place_stages:
                    target_box = place_pose.copy()
                    target_box.translation[2] += lift
                    targets = {
                        side: target_box * grasp_box_in_palm[side].inverse()
                        for side in ('left', 'right')
                    }
                    result = kin.ik(targets, q, use_waist=True, free_normal_roll=False)
                    if not result.success:
                        failures.append((seed, shelf_top, name, result.position_error))
                        break
                    q = result.q

                if result.success:
                    targets = kin.palms(q)
                    for side in ('left', 'right'):
                        targets[side].translation -= 0.04 * targets[side].rotation[:, 2]
                    result = kin.ik(targets, q, use_waist=True, free_normal_roll=False)
                    if not result.success:
                        failures.append((seed, shelf_top, 'retreat', result.position_error))
    assert not failures, failures
