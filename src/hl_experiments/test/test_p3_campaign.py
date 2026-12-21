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
from p3_course import DEFAULT_COURSE, course_summary  # noqa: E402, I100, I101
from run_p3_navigation import evaluate_course_gate, evaluate_station_gate  # noqa: E402, I100, I101


def test_course_gate_requires_all_frozen_course_criteria():
    distance, turns = course_summary(DEFAULT_COURSE)
    checks = evaluate_course_gate(distance, turns, 20, 20, 1, 20, 0, 0.08, 20, 0.5, 20, 20)

    assert checks and all(checks.values())


@pytest.mark.parametrize('trial_count,runs_per_trial', [(19, 1), (20, 2)])
def test_repeated_runs_do_not_count_as_twenty_independent_trials(trial_count, runs_per_trial):
    distance, turns = course_summary(DEFAULT_COURSE)
    checks = evaluate_course_gate(distance, turns, trial_count, trial_count, runs_per_trial,
                                  trial_count, 0, 0.08, trial_count, 0.6, trial_count,
                                  trial_count)

    assert not checks['at_least_20_independent_course_trials']


def test_station_mission_gate_measures_station_success_and_falls():
    checks = evaluate_station_gate(20, 20, 1, 18, 0, 20)

    assert checks['at_least_20_independent_station_trials']
    assert checks['no_falls']
    assert checks['station_navigation_success_at_least_90_percent']


def test_missing_trial_evidence_cannot_pass_velocity_or_rtf_checks():
    checks = evaluate_course_gate(20.0, 4, 20, 20, 1, 20, 0, 0.08, 19, 0.6, 19, 20)

    assert not checks['velocity_rmse_below_0p1_m_s']
    assert not checks['minimum_rtf_at_least_0p5']


def test_course_gate_rejects_incomplete_route_trials():
    checks = evaluate_course_gate(20.0, 4, 20, 20, 1, 19, 0, 0.08, 20, 0.6, 20, 20)

    assert not checks['every_course_trial_completed']


def test_missing_mcap_invalidates_evidence_gate():
    checks = evaluate_course_gate(20.0, 4, 20, 20, 1, 20, 0, 0.08, 20, 0.6, 20, 19)

    assert not checks['mcap_recording_for_every_trial']
