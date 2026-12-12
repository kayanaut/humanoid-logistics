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
"""The arm demo's motion keeps the arms clear of the P1 cell, the box and the body."""

import pathlib
import sys

import numpy as np
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / 'scripts'))

import arm_demo  # noqa: E402, I100
from hl_manipulation import robot_model  # noqa: E402, I100
from hl_manipulation.kinematics import ARM_JOINTS  # noqa: E402, I100

SEEDS = range(20)
STEPS = 10           # samples per segment of the straight joint path
CLEARANCE = 0.04     # m


@pytest.fixture(scope='module')
def cells():
    from hl_gazebo import scenario
    config = scenario.load_config('p1_cell')
    obstacles = []
    for seed in SEEDS:
        static, box = robot_model.scenario_obstacles(scenario.sample(seed, config), config)
        obstacles.append([*static, box])
    return config, obstacles


def path(start):
    """Yield the joint positions along the motion: straight lines between the poses."""
    previous = dict(start)
    for _, pose in arm_demo.MOTION:
        target = {**start, **pose}
        for s in np.linspace(0.0, 1.0, STEPS + 1)[1:]:
            yield {j: previous[j] + s * (target[j] - previous[j]) for j in start}
        previous = target


def test_motion_clears_the_p1_cell_from_the_spawn_posture(cells):
    config, obstacles = cells
    posture = robot_model.posture(config[0]['robot_posture'])
    arms = [j for side in ARM_JOINTS.values() for j in side]
    start = {**posture, **{j: posture.get(j, 0.0) for j in arms}}
    worst = (np.inf,)
    for positions in path(start):
        for world in obstacles:
            worst = min(worst, robot_model.clearance(positions, world))
    assert worst[0] >= CLEARANCE, worst
