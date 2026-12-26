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
from p3_profiles import ENVELOPE, LATERAL_M_S  # noqa: E402, I100
import run_p3_pilot  # noqa: E402, I100
from run_p3_navigation import (  # noqa: E402, I100, I101
    arrival_errors, evaluate_course_gate, evaluate_station_gate, p3_launch_command)
from run_p3_payload_sweep import (  # noqa: E402, I100
    COMMANDS, condition_row, conditions, pilot_arguments, response)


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
              'domain_id': 140, 'foot_contact_radius_m': None, 'posture': 'p3_walk',
              'payload_mass': 0.0}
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


def test_a_payload_trial_passes_the_posture_and_the_mass_to_the_launch():
    args = trial_arguments(posture='carry', payload_mass=1.5)

    command = p3_launch_command(args, 500, pathlib.Path('out'))

    assert 'posture:=carry' in command
    assert 'payload_mass:=1.5' in command


def test_the_sweep_walks_the_gate_posture_first_and_then_each_mass():
    assert conditions([0.0, 2.0]) == [
        ('walk', 'p3_walk', 0.0), ('carry_0kg', 'carry', 0.0), ('carry_2kg', 'carry', 2.0)]
    assert conditions([2.0], 'carry_close')[1] == ('carry_close_2kg', 'carry_close', 2.0)


def monitor_row(time_s, command, actual, supported='False'):
    keys = ('cmd_vx_m_s', 'cmd_vy_m_s', 'cmd_wz_rad_s', 'actual_vx_m_s', 'actual_vy_m_s',
            'actual_wz_rad_s')
    return {'sim_time_s': str(time_s), 'supported': supported,
            **{key: str(value) for key, value in zip(keys, (*command, *actual))}}


def test_the_response_skips_the_support_and_the_first_seconds_of_each_command():
    back = (-0.2, 0.0, 0.0)
    rows = [
        monitor_row(1.0, (0.0, 0.0, 0.0), (0.9, 0.0, 0.0), supported='True'),
        monitor_row(10.0, back, (0.9, 0.0, 0.0)),
        monitor_row(12.0, back, (0.2, 0.0, 0.0)),
        monitor_row(13.0, back, (0.3, 0.0, 0.0)),
        monitor_row(20.0, (0.0, 0.2, 0.0), (0.0, 0.9, 0.0)),
        monitor_row(22.0, (0.0, 0.2, 0.0), (0.0, 0.1, 0.0)),
    ]

    got = response(rows)

    assert got['backward'] == 0.25
    assert got['left'] == 0.1
    assert got['stop'] is None


def test_a_sweep_row_takes_the_worst_tilt_and_counts_saturation():
    results = [
        {'result': 'complete',
         'metrics': {'max_abs_roll_rad': 0.1, 'hal_saturated_joint_samples': 2}},
        {'result': 'fall', 'metrics': {'max_abs_roll_rad': 0.9, 'fall_count': 1,
                                       'hal_saturated_joint_samples': 3}}]

    row = condition_row('carry_2kg', 2.0, results, [])

    assert (row['completed'], row['falls']) == (1, 1)
    assert row['max_abs_roll_rad'] == 0.9
    assert row['max_abs_pitch_rad'] is None
    assert row['hal_saturated_joint_samples'] == 5


def test_the_sweep_judges_every_command_of_the_envelope_profile():
    judged = [command for command, _ in COMMANDS.values()]

    for _, stage, vx, wz in ENVELOPE:
        sent = (vx, LATERAL_M_S.get(stage, 0.0), wz)
        assert sent in judged, stage
        assert abs(sent[1]) <= 0.2, 'the velocity gate caps sideways speed at 0.2 m/s'


def test_the_sweep_passes_launch_names_that_the_p3_launch_declares():
    argv = pilot_arguments('carry', 2.0, pathlib.Path('out'), 3, 150)
    passed = dict(argv[i + 1].split('=', 1) for i, item in enumerate(argv)
                  if item == '--launch-arg')
    launch = (pathlib.Path(__file__).resolve().parents[2] / 'hl_bringup' / 'launch' /
              'p3.launch.py').read_text()

    assert passed == {'posture': 'carry', 'payload_mass': '2.0'}
    for name in passed:
        assert f"    '{name}': " in launch, name


def test_the_pilot_rejects_the_launch_syntax_that_ros2_launch_would_ignore(
        tmp_path, monkeypatch):
    monkeypatch.setattr(run_p3_pilot, 'run_trial', lambda *_: pytest.fail('launched'))

    with pytest.raises(SystemExit):
        run_p3_pilot.main(['--trials', '1', '--output', str(tmp_path),
                           '--launch-arg', 'posture:=carry'])
