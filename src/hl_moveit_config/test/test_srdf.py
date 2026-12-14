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
"""The SRDF groups, named states and collision matrix (issue #3), checked with pinocchio."""

import functools
import pathlib
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pinocchio as pin
import pytest
import yaml

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))
import collision_matrix  # noqa: E402, I100

SRDF_PATH = pathlib.Path(__file__).resolve().parents[1] / 'config' / 'g1.srdf'
ARM = ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow', 'wrist_roll', 'wrist_pitch',
       'wrist_yaw')
STATES = ('home', 'pre_grasp', 'carry', 'pre_place')
LIMIT_MARGIN = 1e-6  # rad


@functools.lru_cache
def urdf():
    return collision_matrix.robot_urdf()


@functools.lru_cache
def srdf():
    return ET.fromstring(SRDF_PATH.read_text())


@functools.lru_cache
def model():
    robot = pin.buildModelFromXML(urdf())
    share = str(pathlib.Path(get_package_share_directory('hl_description')).parent)
    geometry = pin.buildGeomFromUrdfString(robot, urdf(), pin.GeometryType.COLLISION,
                                           package_dirs=[share])
    geometry.addAllCollisionPairs()
    pin.removeCollisionPairsFromXML(robot, geometry, SRDF_PATH.read_text())
    return robot, geometry


def group_joints(name):
    group = next(g for g in srdf().iter('group') if g.get('name') == name)
    joints = [j.get('name') for j in group.findall('joint')]
    for sub in group.findall('group'):
        joints += group_joints(sub.get('name'))
    return joints


def named_state(name):
    """Full joint positions of a named state: both arm entries on the P1 'home' legs."""
    postures = yaml.safe_load((pathlib.Path(get_package_share_directory('hl_description')) /
                               'config' / 'postures.yaml').read_text())['postures']
    positions = dict(postures['home'])
    for entry in srdf().iter('group_state'):
        if entry.get('name') == name:
            positions.update({j.get('name'): float(j.get('value')) for j in entry})
    return positions


def configuration(positions):
    robot, _ = model()
    q = pin.neutral(robot)
    for name, value in positions.items():
        q[robot.joints[robot.getJointId(name)].idx_q] = value
    return q


def test_groups_hold_the_arm_chains():
    for side in ('left', 'right'):
        assert group_joints(f'{side}_arm') == [f'{side}_{j}_joint' for j in ARM]
    assert sorted(group_joints('both_arms')) == sorted(
        ['waist_yaw_joint'] + group_joints('left_arm') + group_joints('right_arm'))


@pytest.mark.parametrize('state', STATES)
def test_named_state_is_defined_for_both_arms(state):
    groups = {e.get('group') for e in srdf().iter('group_state') if e.get('name') == state}
    assert groups == {'left_arm', 'right_arm'}


@pytest.mark.parametrize('state', STATES)
def test_named_state_lies_within_the_joint_limits(state):
    robot, _ = model()
    q = configuration(named_state(state))
    assert (q >= robot.lowerPositionLimit - LIMIT_MARGIN).all()
    assert (q <= robot.upperPositionLimit + LIMIT_MARGIN).all()


@pytest.mark.parametrize('state', STATES)
def test_named_state_is_free_of_self_collision(state):
    robot, geometry = model()
    data, geometry_data = robot.createData(), pin.GeometryData(geometry)
    pin.computeCollisions(robot, data, geometry, geometry_data, configuration(named_state(state)),
                          False)
    hits = []
    for index, pair in enumerate(geometry.collisionPairs):
        if geometry_data.collisionResults[index].isCollision():
            hits.append((geometry.geometryObjects[pair.first].name,
                         geometry.geometryObjects[pair.second].name))
    assert not hits, f'{state}: {hits}'


def test_matrix_was_generated_from_the_current_urdf():
    text = SRDF_PATH.read_text()
    assert collision_matrix.BEGIN in text and collision_matrix.END in text
    assert collision_matrix.recorded_hash(text) == collision_matrix.geometry_hash(urdf()), (
        'the URDF changed: run src/hl_moveit_config/scripts/collision_matrix.py')


def test_manual_pairs_are_the_listed_overlaps():
    pairs = collision_matrix.disabled_pairs(SRDF_PATH.read_text())
    manual = {frozenset(p[:2]) for p in collision_matrix.MANUAL}
    assert {pair for pair, reason in pairs.items() if reason == 'User'} <= manual
    assert manual <= set(pairs)
    links = {link.get('name') for link in ET.fromstring(urdf()).iter('link')}
    assert all(set(pair) <= links for pair in pairs)


def test_the_check_detects_self_collision():
    """Negative control: some random states within the limits must collide."""
    import numpy as np
    robot, geometry = model()
    assert len(geometry.geometryObjects) > 20 and len(geometry.collisionPairs) > 100
    data, geometry_data = robot.createData(), pin.GeometryData(geometry)
    rng = np.random.default_rng(1)
    span = robot.upperPositionLimit - robot.lowerPositionLimit
    colliding = sum(
        pin.computeCollisions(robot, data, geometry, geometry_data,
                              robot.lowerPositionLimit + rng.random(robot.nq) * span, True)
        for _ in range(50))
    assert colliding > 0
