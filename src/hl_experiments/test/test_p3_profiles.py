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
from p3_profiles import PILOT, REFERENCE, stage_at  # noqa: E402, I100, I101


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
