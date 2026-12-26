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

import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))
from p3_profiles import LATERAL_M_S, PILOT, PROFILES, REFERENCE  # noqa: E402, I100, I101
from p3_profiles import PULSE_DURATIONS_S, PULSE_STEP  # noqa: E402, I101
from p3_profiles import RELEASING, SIDEWAYS_SPEEDS_M_S, SIDEWAYS_STEP  # noqa: E402, I101
from p3_profiles import stage_at  # noqa: E402


def test_pilot_measures_thirty_seconds_unsupported_then_five_metres_and_stop():
    assert sum(stage[0] for stage in PILOT) == 60.0
    assert PILOT == [
        (30.0, 'unsupported_stand', 0.0, 0.0),
        (20.0, 'forward_5m', 0.25, 0.0),
        (10.0, 'controlled_stop', 0.0, 0.0),
    ]


def test_reference_sequence_is_sixty_seconds_with_two_metres_of_turn():
    assert sum(stage[0] for stage in REFERENCE) == 60.0
    turn = next(stage for stage in REFERENCE if stage[1] == 'turn')
    assert turn[0] * turn[3] == pytest.approx(2.0)


def test_stage_selection_uses_half_open_intervals():
    assert stage_at(PILOT, 29.999)[0] == 'unsupported_stand'
    assert stage_at(PILOT, 30.0)[0] == 'forward_5m'
    assert stage_at(PILOT, 50.0)[0] == 'controlled_stop'
    assert stage_at(PILOT, 60.0)[0] == 'complete'


def test_every_sideways_step_starts_from_a_standstill_and_has_both_sides():
    moving = [(index, name) for index, (_, name, _, _) in enumerate(SIDEWAYS_STEP)
              if name in LATERAL_M_S]
    assert sorted(LATERAL_M_S[name] for _, name in moving) == sorted(
        [side * speed for speed in SIDEWAYS_SPEEDS_M_S for side in (-1, 1)])
    for index, name in moving:
        before = SIDEWAYS_STEP[index - 1][1]
        assert before == 'stand' or before.startswith('stop_'), name


def test_every_pulse_moves_along_one_axis_and_then_stands():
    pulses = [(index, stage) for index, stage in enumerate(PULSE_STEP) if '_pulse_' in stage[1]
              and not stage[1].startswith('stop_')]
    assert len(pulses) == 6 * len(PULSE_DURATIONS_S)
    for index, (duration, name, vx, wz) in pulses:
        assert duration in PULSE_DURATIONS_S
        assert sum(value != 0.0 for value in (vx, LATERAL_M_S.get(name, 0.0), wz)) == 1, name
        assert PULSE_STEP[index + 1][1] == f'stop_{name}'


def test_only_the_reference_sequence_keeps_the_support():
    assert set(PROFILES) - set(RELEASING) == {'reference'}
