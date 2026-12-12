#!/usr/bin/env python3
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

"""Reconcile audited same-outcome retries for Gazebo shutdown failures only."""

import argparse
import json
from pathlib import Path
import re

from p1_report import summarize, write_report


def read_audited(path):
    report = json.loads(path.read_text())
    audit = json.loads((path.parent / 'mcap_audit.json').read_text())
    rows = report['trials']
    audited = {(r['seed'], r['bag'], r['success']) for r in audit['rows']}
    if (audit['errors'] or audit['snapshot_id'] != report['snapshot_id']
            or sorted(r['seed'] for r in rows) != sorted(report['seeds'])
            or len(set(report['seeds'])) != len(rows)
            or audited != {(r['seed'], r['bag'], r['mission_success']) for r in rows}):
        raise ValueError(f'{path} requires a complete, matching MCAP audit')
    return report


def shutdown_failed(row):
    """Exclude any other failure, crash, missing recording or mismatched status."""
    if (row.get('artifact_errors') != ['node exception or process death']
            or row.get('worker_error')):
        return False
    log = Path(row['log']).read_text(errors='replace')
    deaths = [line for line in log.splitlines() if 'process has died' in line]
    return bool(
        len(deaths) == 1 and re.search(r'\[gz-\d+\].*exit code -9,', deaths[0])
        and 'Traceback (' not in log and 'terminate called' not in log
        and re.search(r'record_trial\.py-\d+\]: process has finished cleanly', log)
        and 0 <= log.find("escalating to 'SIGKILL'") < log.index('process has died'))


def reconcile(original, retries):
    rows = {r['seed']: r for r in original['trials']}
    retry_log = []
    elapsed = original['elapsed_s']
    for repeat in retries:
        if (repeat['snapshot_id'] != original['snapshot_id']
                or repeat['workers'] != original['workers']):
            raise ValueError('retry snapshot or worker limit differs from the original')
        elapsed += repeat['elapsed_s']
        for replacement in repeat['trials']:
            seed = replacement['seed']
            old = rows[seed]
            if not shutdown_failed(old):
                raise ValueError(f'seed {seed} is ineligible for a shutdown retry')
            for key in ('snapshot_id', 'state', 'mission_success', 'action_status', 'cpu_quota',
                        'grasp_mode', 'object_source', 'camera', 'lidar', 'estop_engaged'):
                if replacement[key] != old[key]:
                    raise ValueError(f'seed {seed} changed {key} on retry')
            retry_log.append({'seed': seed, 'original_bag': old['bag'], 'original_log': old['log'],
                              'retry_bag': replacement['bag'], 'retry_log': replacement['log']})
            rows[seed] = replacement
    trials = list(rows.values())
    # Earlier runners classified every move_group timeout as a planning
    # failure. Correct only cases with explicit execution timeout feedback.
    for row in trials:
        if ('error code -6' in row.get('failure_reason', '') and
                'waitForExecution timed out' in Path(row['log']).read_text(errors='replace')):
            row['failure_stage'] = 'execution'
    result = summarize(trials, original['seeds'], elapsed, original['snapshot_id'])
    result.update(trials=trials, workers=original['workers'], shutdown_retries=retry_log,
                  initial_elapsed_s=original['elapsed_s'],
                  initial_infrastructure_failures=original['infrastructure_failures'],
                  attempts=len(trials) + len(retry_log))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('original', type=Path)
    parser.add_argument('retries', type=Path, nargs='+')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = reconcile(read_audited(args.original), [read_audited(p) for p in args.retries])
    args.output.mkdir(parents=True, exist_ok=False)
    write_report(args.output, result)
    (args.output / 'local_array.json').write_text(json.dumps(result, indent=2) + '\n')
    print(f"{result['successes']} successes in {len(result['seeds'])} seeds, "
          f"{result['attempts']} attempts, {result['elapsed_s']} s including retries")
    return int(bool(result['infrastructure_failures']))


if __name__ == '__main__':
    raise SystemExit(main())
