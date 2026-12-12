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
"""The robot clears the P1 cell: at spawn, and while it picks a box and places it on a slot."""

import math
import pathlib
import sys

import numpy as np
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

import cell_fixtures as fx  # noqa: E402, I100
import test_kinematics  # noqa: E402, I100
from hl_manipulation.kinematics import palm_targets, UPPER_BODY_JOINTS  # noqa: E402, I100

SEEDS = range(50)
SPAWN_CLEARANCE = 0.05  # m, arms to cell, box and body in the spawn posture


@pytest.fixture(scope='module')
def cells():
    from hl_gazebo import scenario
    config = scenario.load_config('p1_cell')
    return config, [scenario.sample(seed, config) for seed in SEEDS]


def test_cell_spawns_the_robot_in_a_posture_that_exists(cells):
    (config, _), _ = cells
    assert config['robot_posture'] in fx.posture_names()


def test_spawn_posture_keeps_the_arms_clear_of_cell_box_and_body(cells):
    (config, _), records = cells
    positions = fx.posture(config['robot_posture'])
    robot = fx.robot_collision()
    worst = min(robot.distances(positions, [*static, box], fx.ARM_LINKS)[0]
                for static, box in (fx.scenario_obstacles(r, cells[0]) for r in records))
    assert worst[0] >= SPAWN_CLEARANCE, worst
    body = robot.self_distances(positions, ['elbow', 'wrist', 'hand'], fx.BODY_LINKS)[0]
    assert body[0] >= SPAWN_CLEARANCE, body


def test_stand_posture_would_put_the_hands_into_the_table(cells):
    config, records = cells
    lowest = min(records, key=lambda r: r.table_top)
    static, _ = fx.scenario_obstacles(lowest, config)
    table = [o for o in static if o.name.startswith('table/top')]
    assert fx.robot_collision().distances(fx.posture('stand'), table, ['hand'])[0][0] < 0.0


def arm_positions(q):
    positions = dict(fx.posture('stand'))
    positions.update(zip(UPPER_BODY_JOINTS, q))
    return positions


def test_pick_stages_keep_the_arms_off_table_and_shelf(cells):
    config, records = cells
    kin, robot = fx.upper_body_kinematics(), fx.robot_collision()
    q0 = kin.vector(fx.posture(config[0]['robot_posture']))
    worst = (math.inf,)
    for record in records[:20]:
        static, _ = fx.scenario_obstacles(record, config)
        size = np.array(record.box.size)
        pose = fx.to_pelvis(record.box.pose)
        for offsets in test_kinematics.PICK_STAGES.values():
            result = kin.ik(palm_targets(pose, size, **offsets), q0)
            assert result.success
            worst = min(worst, robot.distances(arm_positions(result.q), static,
                                               fx.ARM_LINKS)[0])
    assert worst[0] > 0.0, worst


def test_place_stages_keep_the_arms_off_table_and_shelf(cells):
    config, records = cells
    kin, robot = fx.upper_body_kinematics(), fx.robot_collision()
    worst = (math.inf,)
    for record in records[:20]:
        static, _ = fx.scenario_obstacles(record, config)
        size = np.array(record.box.size)
        x, y = record.slot_pose[:2]
        heading = math.atan2(y, x)
        q0 = kin.vector(fx.posture('stand'))
        q0[UPPER_BODY_JOINTS.index('waist_yaw_joint')] = heading
        pose = fx.to_pelvis(record.slot_pose)
        for offsets in test_kinematics.PLACE_STAGES.values():
            result = kin.ik(palm_targets(pose, size, heading=heading, **offsets), q0,
                            use_waist=True)
            assert result.success
            worst = min(worst, robot.distances(arm_positions(result.q), static,
                                               fx.ARM_LINKS)[0])
    assert worst[0] > 0.0, worst


def test_assisted_contact_and_carry_clearance(cells):
    """Check all nominal assisted targets before any live trajectory runs."""
    from xml.etree import ElementTree

    from ament_index_python.packages import get_package_share_directory
    from hl_manipulation.ik_planner import solve_clear_ik
    from hl_manipulation.kinematics import assisted_approach_seed, assisted_palm_targets

    srdf = pathlib.Path(get_package_share_directory('hl_moveit_config')) / 'config/g1.srdf'
    disabled = [frozenset((item.get('link1'), item.get('link2')))
                for item in ElementTree.parse(srdf).findall('disable_collisions')]
    config, records = cells
    kin, robot = fx.upper_body_kinematics(), fx.robot_collision()
    for record in records:
        source = fx.to_pelvis(record.box.pose)
        slot = fx.to_pelvis(record.slot_pose)
        static, box = fx.scenario_obstacles(record, config)
        q = assisted_approach_seed()
        for standoff, lift in ((0.08, 0.12), (0.05, 0.), (0., 0.)):
            targets = assisted_palm_targets(source, record.box.size, standoff=standoff, lift=lift)
            q = solve_clear_ik(kin, robot, disabled, targets, q, use_waist=True, max_reseeds=0)
            assert robot.distances(arm_positions(q), static, fx.ARM_LINKS)[0][0] > 0.
        clearance = min(distance for distance, link, _ in robot.distances(arm_positions(q), [box])
                        if 'hand' not in link)
        assert clearance >= .005, (record.seed, clearance)
        grasp = {side: source.inverse() * pose for side, pose in kin.palms(q).items()}
        for pose, lift in ((source, .10), (slot, .08), (slot, .06), (slot, 0.)):
            target = pose.copy()
            target.translation[2] += lift
            targets = {side: target * offset for side, offset in grasp.items()}
            q = solve_clear_ik(kin, robot, disabled, targets, q, use_waist=True, max_reseeds=0)
            jac = kin.point_jacobian(q, 'right_wrist_yaw_link', target.translation)
            torques = kin.gravity(q) + 9.81 * record.box.mass * jac[2]
            for joint in ('right_wrist_pitch_joint', 'right_wrist_yaw_joint'):
                assert abs(torques[UPPER_BODY_JOINTS.index(joint)]) <= 5., (record.seed, joint)
