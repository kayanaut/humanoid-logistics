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
"""The frozen physics-grasp settings of issue #9 reach the skill server and stay plannable."""

import ast
import pathlib
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

import cell_fixtures as fx  # noqa: E402, I100
from hl_manipulation.contact import PALM_PAD_MU, PHYSICS_GRASP  # noqa: E402, I100
from hl_manipulation.ik_planner import IKPlanningError, solve_clear_ik  # noqa: E402, I100
from hl_manipulation.kinematics import palm_targets  # noqa: E402, I100

SERVER = pathlib.Path(__file__).resolve().parent.parent / 'scripts' / 'manipulation_server.py'
# The stages of a physics pick, as the skill server plans them before it moves.
PICK_STAGES = ({'standoff': 0.08, 'lift': 0.12}, {'standoff': 0.05}, {}, 'squeeze')


def test_frozen_values_match_the_tuning_note():
    """docs/performance/p1_contact_tuning.md reports trials with exactly these values."""
    assert PHYSICS_GRASP == {
        'squeeze_m': 0.01,
        'lift_contact_offset': 0.0,
        'physics_use_waist': False,
        'physics_free_roll': False,
        'physics_roll_fallback': True,
    }
    assert PALM_PAD_MU == 1.0


def test_skill_server_takes_its_defaults_from_the_frozen_values():
    declared = {}
    for node in ast.walk(ast.parse(SERVER.read_text())):
        if (isinstance(node, ast.Call) and getattr(node.func, 'attr', '') == 'declare_parameter'
                and isinstance(node.args[0], ast.Constant)):
            declared[node.args[0].value] = ast.unparse(node.args[1])
    for key in PHYSICS_GRASP:
        assert declared.get(key) == f"PHYSICS_GRASP['{key}']", key


def test_box_friction_sets_the_grip():
    """DART takes the smaller coefficient, so the pads must not be the weaker surface."""
    from hl_gazebo import scenario
    config, _ = scenario.load_config('p1_cell')
    low, high = config['box']['mu']
    assert 0.0 < low <= high <= PALM_PAD_MU


@pytest.fixture(scope='module')
def planner():
    kin = fx.upper_body_kinematics()
    srdf = ET.parse(get_package_share_directory('hl_moveit_config') + '/config/g1.srdf')
    disabled = {frozenset((item.get('link1'), item.get('link2')))
                for item in srdf.getroot().findall('disable_collisions')}
    return kin, fx.robot_collision(), disabled


def plan_physics_pick(planner, record):
    """Plan the pick stages as the skill server does: fixed roll first, free roll second."""
    kin, collision, disabled = planner
    box = fx.to_pelvis(record.box.pose)
    size = np.array(record.box.size)
    home = kin.vector(fx.posture('home'))
    rolls = (False, True) if PHYSICS_GRASP['physics_roll_fallback'] else (False,)
    for free_roll in rolls:
        q = home.copy()
        try:
            for offsets in PICK_STAGES:
                if offsets == 'squeeze':
                    offsets = {'squeeze': PHYSICS_GRASP['squeeze_m']}
                q = solve_clear_ik(
                    kin, collision, disabled, palm_targets(box, size, **offsets), q,
                    use_waist=PHYSICS_GRASP['physics_use_waist'], free_normal_roll=free_roll,
                    max_reseeds=180, preferred_clearance=0.005, seed=42,
                    nominal=kin.vector(fx.posture('home'), q))
            return free_roll
        except IKPlanningError as error:
            failure = error
    raise failure


def test_frozen_settings_plan_the_first_20_seeds(planner):
    """
    Every seeded box gets a pick plan with 5 mm self-clearance.

    This replays the server's planner without Gazebo. In the 50-trial run, the same six seeds
    (1, 4, 6, 11, 12 and 17) needed the free-roll fallback as here.
    """
    from hl_gazebo import scenario
    cell = scenario.load_config('p1_cell')
    rolls, failures = {}, []
    for seed in range(20):
        try:
            rolls[seed] = plan_physics_pick(planner, scenario.sample(seed, cell))
        except IKPlanningError as error:
            failures.append((seed, str(error)))
    assert not failures, failures
    # A fixed roll keeps the box level, so the fallback must stay the exception.
    assert sum(rolls.values()) <= 6, rolls
