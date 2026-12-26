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

"""The shaper that keeps Nav2's commands out of the walking policy's dead zone."""

import pathlib
import sys

import pytest
import yaml

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))
from cmd_vel_shaper import shape  # noqa: E402, I100, I101

SETTINGS = {'minimum_linear_x': 0.2, 'minimum_linear_y': 0.2, 'minimum_angular_z': 0.2,
            'input_deadband': 0.05, 'lateral_deadband': 0.02}
CONFIG = pathlib.Path(__file__).resolve().parents[1] / 'config'


def test_the_walking_gate_passes_the_raised_sidestep_while_the_robot_holds_a_box():
    gate = yaml.safe_load((CONFIG / 'gate_walking.yaml').read_text())
    held = gate['hl_cmd_vel_gate']['ros__parameters']['max_velocity_holding']
    assert held[1] >= SETTINGS['minimum_linear_y']


@pytest.mark.parametrize('vy', [0.024, 0.05, 0.078, -0.03])
def test_a_lone_sideways_correction_is_raised_to_a_step_the_policy_takes(vy):
    assert shape(0.0, vy, 0.0, **SETTINGS) == (0.0, 0.2 if vy > 0 else -0.2, 0.0)


def test_noise_below_the_deadband_does_not_move_the_robot():
    assert shape(0.0, 0.015, 0.0, **SETTINGS) == (0.0, 0.0, 0.0)


def test_a_sideways_command_stays_as_it_is_while_the_robot_walks_or_turns():
    assert shape(0.3, 0.03, 0.0, **SETTINGS) == (0.3, 0.03, 0.0)
    assert shape(0.0, 0.03, 0.25, **SETTINGS) == (0.0, 0.03, 0.25)


def test_the_correction_counts_as_lone_after_tiny_other_commands_are_dropped():
    assert shape(0.01, 0.05, -0.02, **SETTINGS) == (0.0, 0.2, 0.0)


def test_forward_and_turn_keep_their_minimum():
    assert shape(0.1, 0.0, -0.1, **SETTINGS) == (0.2, 0.0, -0.2)
    assert shape(0.0, 0.0, 0.0, **SETTINGS) == (0.0, 0.0, 0.0)
