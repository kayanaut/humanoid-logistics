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
"""The Gate 4 runner: what counts as a delivery, the figures, and no seed twice."""

import json
import pathlib
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))

import run_p4_delivery as campaign  # noqa: E402, I100


def report(success=True, box=(0.4, 2.73, 0.93, 1.6), code='', lowest=0.7, walked=12.0):
    return {'result': {'success': success, 'failure_code': code, 'failure_reason': '',
                       'duration_s': 110.0},
            'box_at_end': list(box), 'slot_pose': [0.4, 2.73, 0.93, 1.6], 'walked_m': walked,
            'lowest_pelvis_m': lowest, 'brake_pushes_sim_s': [1.0]}


def test_a_delivery_needs_the_true_box_in_its_slot():
    assert campaign.judge(500, report())['success']
    beside = campaign.judge(501, report(box=(0.4, 2.83, 0.93, 1.6)))
    assert not beside['success'] and beside['mission_success']
    assert beside['failure_code'] == 'MISPLACED'
    assert campaign.judge(502, None)['failure_code'] == 'NO_REPORT'


def test_a_fall_and_a_drop_are_counted():
    fallen = campaign.judge(503, report(False, (1.0, 1.0, 0.1, 0.0), 'FELL', lowest=0.2))
    assert fallen['fell'] and fallen['dropped']
    assert campaign.judge(504, report())['fell'] is False


def test_the_figures_pass_the_gate_only_after_all_trials():
    records = [campaign.judge(seed, report()) for seed in range(35)]
    records += [campaign.judge(seed, report(False, code='NAV')) for seed in range(35, 50)]
    figures = campaign.summarize(records, 50)
    assert figures['g4_pass'] and figures['delivered'] == 35
    assert figures['failures_by_code'] == {'NAV': 15}
    assert figures['walked_m'] == 600.0 and figures['falls_per_100_m'] == 0.0
    assert not campaign.summarize(records[:-1], 50)['g4_pass']
    assert not campaign.summarize(records[1:] + records[-1:], 50)['g4_pass']
    low, high = figures['success_rate_95']
    assert low == pytest.approx(0.562, abs=0.002) and high == pytest.approx(0.809, abs=0.002)


def args_for(folder):
    return SimpleNamespace(
        output=folder, state_estimator='ekf', localization='amcl', scenario='p4_warehouse',
        record_profile='p2', nav_params='/tmp/nav2.yaml', domain_id=150, timeout_wall=1.0,
        grasp_mode='assisted')


def test_the_launch_localizes_the_robot_and_sees_with_the_camera(tmp_path):
    command = campaign.launch_command(args_for(tmp_path), 500, tmp_path / 'seed_500')
    for argument in ('localization:=amcl', 'state_estimator:=ekf', 'camera:=true', 'seed:=500',
                     'object_source:=fiducial', 'navigation_params:=/tmp/nav2.yaml'):
        assert argument in command


def test_a_physics_trial_launches_without_the_grasp_assist(tmp_path):
    args = args_for(tmp_path)
    assert 'grasp_assist:=true' in campaign.launch_command(args, 500, tmp_path)
    args.grasp_mode = 'physics'
    command = campaign.launch_command(args, 500, tmp_path)
    assert 'grasp_mode:=physics' in command and 'grasp_assist:=false' in command


def test_no_seed_runs_twice(tmp_path, monkeypatch):
    monkeypatch.setattr(campaign.subprocess, 'Popen', lambda *a, **k: pytest.fail('launched'))
    args = args_for(tmp_path)
    done = tmp_path / 'seed_500'
    done.mkdir()
    (done / 'result.json').write_text(json.dumps({'seed': 500, 'success': True}))
    assert campaign.run_trial(args, 500, 0) == {'seed': 500, 'success': True}
    (tmp_path / 'seed_501').mkdir()
    (tmp_path / 'seed_501' / 'started').write_text('')
    record = campaign.run_trial(args, 501, 0)
    assert record['failure_code'] == 'INTERRUPTED' and not record['success']


def test_picked_seeds_run_once_each_and_decide_no_gate(tmp_path, monkeypatch):
    ran = []

    def trial(args, seed, slot):
        ran.append(seed)
        return campaign.judge(seed, report(False, code='NAV'))

    monkeypatch.setattr(campaign, 'run_trial', trial)
    arguments = ['--output', str(tmp_path), '--nav-params', 'nav.yaml', '--parallel', '1',
                 '--seeds']
    assert campaign.main(arguments + ['7', '3']) == 0
    summary = json.loads((tmp_path / 'summary.json').read_text())
    assert ran == [7, 3] and summary['trials'] == 2 and summary['g4_pass'] is None
    with pytest.raises(SystemExit):
        campaign.main(arguments + ['7', '7'])
