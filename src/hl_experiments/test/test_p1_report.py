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

"""Campaign reports must reject missing workers, stale bags and unequal baselines."""

from argparse import Namespace
from copy import deepcopy
import os
import pathlib
import subprocess
import sys

import pytest
import yaml

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))
from p1_report import compare, summarize  # noqa: E402, I100
from run_p1_campaign import (_check_bag, _ended_as_expected,  # noqa: E402, I100
                             _failure_stage, _parse_parking, _parse_steps, _process_faults,
                             MISSIONS, send_goal)


@pytest.fixture
def trials(tmp_path):
    result = []
    for seed in range(50):
        passed = seed < 45
        row = {
            'seed': seed, 'snapshot_id': 'frozen', 'evidence_complete': True, 'success': passed,
            'state': 'SUCCEEDED' if passed else 'FAILED', 'grasp_only': False,
            'grasp_mode': 'assisted', 'object_source': 'fiducial', 'camera': True, 'lidar': True,
            'failure_stage': '' if passed else 'planning', 'timings': {'wall_s': 1.},
            'pose_error_median_m': .02, 'pose_yaw_error_median_deg': 5.,
        }
        for field in ('log', 'bag', 'action_output_file', 'kpi'):
            path = tmp_path / f'{seed}_{field}'
            path.write_text('sample')
            row[field] = str(path)
        result.append(row)
    return result


def report(rows):
    return summarize(rows, list(range(50)), 50., 'frozen')


def test_gate_thresholds(trials):
    assert report(trials)['g1_campaign_pass']
    trials[1]['success'] = False
    assert not report(trials)['g1_campaign_pass']


def test_diagnostics_cannot_count_for_acceptance(trials):
    trials[0]['grasp_only'] = True
    assert not report(trials)['g1_campaign_pass']


def test_evidence_is_unique_and_complete(trials):
    assert report(trials[:-1])['infrastructure_failures'] == 1
    assert not report(trials[:-1])['g1_campaign_pass']
    trials[1]['bag'] = trials[0]['bag']
    assert report(trials)['infrastructure_failures'] == 2
    assert not report(trials)['g1_campaign_pass']


def test_comparison_rejects_mismatched_trials(trials):
    baseline = dict(report(trials), trials=trials, workers=1)
    parallel = deepcopy(baseline)
    parallel.update(elapsed_s=25., workers=2)
    compare(parallel, baseline)
    assert parallel['outcomes_match_serial'] and parallel['speedup_vs_serial'] == 2.
    parallel['trials'][0]['state'] = 'FAILED'
    compare(parallel, baseline)
    assert not parallel['outcomes_match_serial']
    parallel['snapshot_id'] = 'different'
    with pytest.raises(ValueError):
        compare(parallel, baseline)


def test_only_same_outcome_shutdown_failures_can_be_retried(tmp_path, trials):
    from reconcile_p1 import reconcile

    original = dict(report(trials), trials=trials, workers=4)
    seed = trials[0]
    seed.update(artifact_errors=['node exception or process death'], evidence_complete=False,
                mission_success=True, action_status='SUCCEEDED', cpu_quota=8, estop_engaged=False)
    pathlib.Path(seed['log']).write_text(
        '[INFO] [record_trial.py-10]: process has finished cleanly\n'
        "[ERROR] [gz-1]: escalating to 'SIGKILL'\n"
        '[ERROR] [gz-1]: process has died [pid 90, exit code -9, cmd gz sim]\n')
    replacement = dict(seed, evidence_complete=True, artifact_errors=[])
    retry = {'snapshot_id': 'frozen', 'workers': 4, 'elapsed_s': 30., 'trials': [replacement]}
    result = reconcile(original, [retry])
    assert result['attempts'] == 51 and result['elapsed_s'] == 80.
    assert result['successes'] == 45
    replacement['state'] = 'FAILED'
    with pytest.raises(ValueError):
        reconcile(original, [retry])
    replacement['state'] = 'SUCCEEDED'
    seed['artifact_errors'] = ['KPI mismatch']
    with pytest.raises(ValueError):
        reconcile(original, [retry])


@pytest.mark.parametrize('reason, stage', [
    ('move_group execution failed: status 6, error code -6', 'execution'),
    ('move_group execution failed: status 6, error code -4', 'execution'),
    ('move_group planning failed: status 6, error code -2', 'planning'),
    # The wording before 2026-12-16, so that older records keep the right label.
    ('move_group returned status 6, error code -6', 'execution'),
    ('move_group returned status 6, error code -4', 'execution'),
    ('move_group returned status 6, error code -2', 'planning'),
])
def test_failure_stage_separates_execution_from_planning(reason, stage):
    """Error codes -4 and -6 mean that a valid plan failed while the arms moved."""
    assert _failure_stage(reason) == stage


@pytest.mark.parametrize('reason, stage', [
    ('walk_to_truck failed: not done within 120 s', 'navigation'),
    ('approach_box failed: box is out of sight', 'locomotion'),
    # As the action client prints it, with quotes around the reason.
    ("'approach_box failed: the robot is not localised: no transform'", 'locomotion'),
    ('action server /navigate_to_pose is unavailable', 'navigation'),
    ('lower_arms failed: move_group returned status 6, error code -6', 'execution'),
    ('is_placed failed: the box is out of sight after the retreat', 'place_release'),
])
def test_failure_stage_of_a_delivery(reason, stage):
    assert _failure_stage(reason) == stage


def test_deliveries_report_step_times_but_never_pass_g1(trials):
    assert _parse_steps('') == {}
    for index, row in enumerate(trials):
        row['mission'] = 'delivery'
        row['timings']['mission_sim_s'] = 46. + index % 2
        row['steps_sim_s'] = _parse_steps(f'walk_to_table=3.5;pick={14 + index % 2}.00')
    result = report(trials)
    assert result['step_medians_sim_s'] == {'walk_to_table': 3.5, 'pick': 14.}
    assert result['mission_sim_s']['max'] == 47.
    assert result['successes'] == 45 and not result['g1_campaign_pass']


def test_parking_errors_come_from_the_log():
    log = ('[INFO] [1.2] [hl]: HL_PARKED distance_m=0.0047 side_m=-0.0012 heading_deg=0.31\n'
           '[INFO] [2.2] [hl]: HL_PARKED distance_m=-0.0030 side_m=0.0005 heading_deg=-0.02\n')
    assert _parse_parking(log) == [
        {'distance_m': .0047, 'side_m': -.0012, 'heading_deg': .31},
        {'distance_m': -.0030, 'side_m': .0005, 'heading_deg': -.02}]


def test_report_counts_host_load_and_forced_shutdowns(trials):
    assert report(trials)['real_time_factor_median'] is None
    for index, row in enumerate(trials):
        row['real_time_factor'] = 0.5 if index else 0.2
        row['forced_shutdown'] = index < 3
    result = report(trials)
    assert (result['real_time_factor_median'], result['real_time_factor_min']) == (0.5, 0.2)
    assert result['forced_shutdowns'] == 3


def test_only_a_gazebo_kill_during_shutdown_is_tolerated():
    hang = ("[ERROR] [gz-1]: process[gz-1] failed to terminate '10' seconds after receiving "
            "'SIGINT', escalating to 'SIGTERM'\n"
            '[ERROR] [gz-1]: process has died [pid 93, exit code -9]\n')
    crash = '[ERROR] [gz-1]: process has died [pid 93, exit code -11]\n'
    node = '[ERROR] [move_group-15]: process has died [pid 95, exit code -6]\n'
    assert _process_faults('') == (False, [])
    assert _process_faults(hang) == (True, [])
    assert _process_faults(crash) == (False, ['gz-1'])
    assert _process_faults(crash + hang) == (True, ['gz-1'])
    assert _process_faults(node + hang) == (True, ['move_group-15'])


def test_a_mission_that_failed_early_needs_no_detections(tmp_path):
    args = Namespace(mission='delivery', grasp_only=False, object_source='fiducial')
    later = {'/hl/objects', '/hl/perception/pose_error', '/hl/cmd_vel_skill'}
    topics = {'/joint_states', '/hl/sim/ground_truth/poses', '/hl/sim/scenario',
              '/hl/safety/estop', '/hl/events', '/hl/mission/status',
              *MISSIONS['delivery']['topics']} - later
    bag = tmp_path / 'a.mcap'
    bag.write_bytes(b'\x89MCAP0\r\n')
    (tmp_path / 'metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information': {
        'storage_identifier': 'mcap', 'relative_file_paths': ['a.mcap'],
        'custom_data': {'label': 'x', 'seed': '1', 'profile': 'p2',
                        'locomotion_mode': 'planar'},
        'topics_with_message_count': [{'topic_metadata': {'name': name}, 'message_count': 1}
                                      for name in topics]}}))
    _check_bag(bag, 'x', 1, args, finished=False)
    with pytest.raises(ValueError, match='missing messages'):
        _check_bag(bag, 'x', 1, args)


def test_a_fault_counts_only_when_it_happened_and_had_its_expected_end():
    end = {'mission_success': False, 'failure_code': 'NO_OBJECT'}
    assert _ended_as_expected('detector_lost', end, 'FAULT_INJECTED detector_lost')
    assert not _ended_as_expected('detector_lost', end, '')
    assert not _ended_as_expected('detector_lost', {**end, 'failure_code': 'NAV'},
                                  'FAULT_INJECTED detector_lost')
    assert not _ended_as_expected('detector_dropout', end, 'FAULT_INJECTED detector_dropout')


def test_an_estop_fault_counts_only_when_the_robot_stopped():
    end = {'mission_success': True, 'failure_code': ''}
    assert not _ended_as_expected('odometry_lost', end, 'FAULT_INJECTED odometry_lost')
    assert _ended_as_expected('odometry_lost', end, 'FAULT_INJECTED odometry_lost\n'
                              'E-stop engaged: odometry stale')


# Counts its calls in a file. It stays silent in the first `silent` calls.
CLIENT = """
import pathlib, sys, time
calls = pathlib.Path(sys.argv[1])
calls.write_text(calls.read_text() + 'x')
if len(calls.read_text()) <= int(sys.argv[2]):
    time.sleep(60)
print('Goal accepted with ID: 1')
time.sleep(float(sys.argv[3]))
print('Goal finished with status: SUCCEEDED')
"""


def client(tmp_path, silent, mission_time=0.0):
    (tmp_path / 'calls').write_text('')
    return [sys.executable, '-c', CLIENT, str(tmp_path / 'calls'), str(silent),
            str(mission_time)]


def test_a_goal_without_an_answer_is_sent_again(tmp_path):
    """Seen on 2026-12-16: the answer got lost, and the runner waited 300 s for nothing."""
    result, sends = send_goal(client(tmp_path, 1), dict(os.environ), 30.0, answer_timeout=1.0)
    assert sends == 2
    assert result.returncode == 0
    assert result.stdout.splitlines() == ['Goal accepted with ID: 1',
                                          'Goal finished with status: SUCCEEDED']


def test_an_accepted_goal_is_never_sent_again(tmp_path):
    _, sends = send_goal(client(tmp_path, 0, 3.0), dict(os.environ), 30.0, answer_timeout=1.0)
    assert sends == 1
    with pytest.raises(subprocess.TimeoutExpired) as error:
        send_goal(client(tmp_path, 0, 20.0), dict(os.environ), 3.0, answer_timeout=1.0)
    assert 'Goal accepted' in error.value.output
    assert (tmp_path / 'calls').read_text() == 'x'
