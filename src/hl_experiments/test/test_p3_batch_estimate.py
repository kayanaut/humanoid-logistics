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
from run_p3_pilot import projected_batch_wall_s  # noqa: E402


def test_batch_projection_uses_observed_trial_durations():
    durations = (90.0, 70.0, 60.0, 40.0)

    assert projected_batch_wall_s(durations, 1) == 260.0
    assert projected_batch_wall_s(durations, 2) == 130.0
    assert projected_batch_wall_s(durations, 4) == 90.0


def test_batch_projection_waits_for_a_completed_trial_sample():
    assert projected_batch_wall_s((), 2) is None


@pytest.mark.parametrize('workers', [0, -1])
def test_batch_projection_rejects_non_positive_worker_count(workers):
    with pytest.raises(ValueError, match='worker count'):
        projected_batch_wall_s((30.0,), workers)


@pytest.mark.parametrize('duration', [-1.0, float('nan'), float('inf')])
def test_batch_projection_rejects_invalid_trial_durations(duration):
    with pytest.raises(ValueError, match='durations'):
        projected_batch_wall_s((duration,), 2)
