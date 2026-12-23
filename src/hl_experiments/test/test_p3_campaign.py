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
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))
from p3_course import (  # noqa: E402, I100, I101
    DEFAULT_COURSE, course_summary, first_message_time, LIDAR_TIMEOUT_S, spread)
from run_p3_navigation import (  # noqa: E402, I100, I101
    arrival_errors, evaluate_course_gate, evaluate_station_gate, p3_launch_command)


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

    assert not checks['averaged_velocity_rmse_below_0p1_m_s']
    assert not checks['minimum_rtf_at_least_0p5']


def test_course_gate_rejects_incomplete_route_trials():
    checks = evaluate_course_gate(20.0, 4, 20, 20, 1, 19, 0, 0.08, 20, 0.6, 20, 20)

    assert not checks['every_course_trial_completed']


def test_missing_mcap_invalidates_evidence_gate():
    checks = evaluate_course_gate(20.0, 4, 20, 20, 1, 20, 0, 0.08, 20, 0.6, 20, 19)

    assert not checks['mcap_recording_for_every_trial']


def test_arrival_errors_cover_direct_goals_and_mission_stations():
    direct = {'goal_results': [{'arrival_position_error_m': 0.1},
                               {'arrival_position_error_m': None}]}
    mission = {'goal_results': [{'arrivals': [{'arrival_position_error_m': 0.2},
                                              {'arrival_position_error_m': 0.05}]}]}
    assert arrival_errors(direct) == [0.1]
    assert arrival_errors(mission) == [0.2, 0.05]
    assert arrival_errors({}) == []


def test_lidar_wait_is_60_s_inside_the_120_s_start_up_limit():
    # Seed 317 of the first station campaign hit the old 20 s wait with no LiDAR message.
    assert LIDAR_TIMEOUT_S == 60.0


def test_first_lidar_time_ignores_later_messages():
    recorded = None
    for elapsed in (17.4, 17.5, 30.0):
        recorded = first_message_time(recorded, elapsed)

    assert recorded == 17.4


def test_spread_skips_trials_that_never_reported_a_time():
    assert spread([21.3, None, 14.7, 18.5]) == {'min': 14.7, 'median': 18.5, 'max': 21.3}
    assert spread([14.0, 16.0]) == {'min': 14.0, 'median': 15.0, 'max': 16.0}
    assert spread([None]) == {'min': None, 'median': None, 'max': None}


def trial_arguments(**changes):
    values = {'camera': False, 'camera_rate': 10.0, 'record_profile': 'p3',
              'state_estimator': 'ekf', 'localization': 'amcl', 'mission': True,
              'domain_id': 140, 'foot_contact_radius_m': None}
    return SimpleNamespace(**{**values, **changes})


def test_a_campaign_launches_without_the_camera_and_records_the_p3_profile():
    command = p3_launch_command(trial_arguments(), 400, pathlib.Path('out'))

    assert 'camera:=false' in command and 'record_profile:=p3' in command
    assert not any(item.startswith(('camera_rate:=', 'world:=')) for item in command)


def test_a_demo_turns_the_camera_on_and_records_the_demo_profile():
    args = trial_arguments(camera=True, record_profile='p3_demo')
    command = p3_launch_command(args, 400, pathlib.Path('out'))

    assert 'camera:=true' in command and 'record_profile:=p3_demo' in command
    assert 'camera_rate:=10.0' in command
    assert any(item.startswith('world:=') and item.endswith('/worlds/p3_demo.sdf')
               for item in command)
