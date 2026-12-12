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

from copy import deepcopy
import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))
from p1_report import compare, summarize  # noqa: E402, I100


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
