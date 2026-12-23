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
"""
Run deliveries that each meet one fault, and report how many missions end as they should.

hl_gazebo/faults.py lists the faults and the expected ends. A fault that can strike at any step
gets ten seeds, so that it meets every step once; the others get five. Run it from a copy of the
tree (scripts/campaign_tree.sh). The result is <output>/faults.csv and <output>/faults.json.
"""

import argparse
import csv
import json
import pathlib
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src' / 'hl_gazebo'))

from hl_gazebo import faults  # noqa: E402, I100

FIELDS = ['fault', 'seed', 'step', 'expected', 'failure_code', 'as_expected', 'recoveries',
          'mission_sim_s', 'real_time_factor', 'failure_reason', 'forced_shutdown', 'bag']


def run_fault(name, seeds, args):
    """Run the deliveries of one fault and return their rows."""
    output = args.output / name
    snapshot = output.parent / f'snapshot_{name}'
    seed_list = ','.join(map(str, seeds))
    subprocess.run([sys.executable, 'scripts/freeze_p1_snapshot.py', '--mission', 'delivery',
                    '--output-dir', str(snapshot), '--seeds', seed_list, '--cpu-quota', '8'],
                   cwd=ROOT, check=True, stdout=subprocess.DEVNULL)
    subprocess.run([sys.executable, 'scripts/run_p1_local_array.py', '--mission', 'delivery',
                    '--seeds', seed_list, '--workers', str(args.workers),
                    '--output', str(output), '--run-id', name, '--launch-arg', f'fault:={name}',
                    '--snapshot-manifest', str(snapshot / 'baseline_snapshot.json')],
                   cwd=ROOT, check=False)
    trials = {row['seed']: row for row in
              json.loads((ROOT / output / 'local_array.json').read_text())['trials']}
    rows = []
    for seed in seeds:
        trial = trials.get(seed, {'failure_reason': 'no result'})
        rows.append({**{key: trial.get(key, '') for key in FIELDS}, 'fault': name, 'seed': seed,
                     'mission_sim_s': trial.get('timings', {}).get('mission_sim_s', ''),
                     'step': faults.plan(name, seed)[0],
                     'expected': faults.FAULTS[name].expected or 'success',
                     'as_expected': bool(trial.get('as_expected'))})
    return rows


def summary(rows):
    by_fault = {}
    for row in rows:
        entry = by_fault.setdefault(row['fault'], {
            'expected': row['expected'], 'trials': 0, 'as_expected': 0})
        entry['trials'] += 1
        entry['as_expected'] += row['as_expected']
    good = sum(row['as_expected'] for row in rows)
    return {'trials': len(rows), 'as_expected': good, 'share': round(good / len(rows), 4),
            'faults': by_fault}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--faults', default=','.join(faults.FAULTS))
    parser.add_argument('--workers', type=int, choices=(1, 2), default=2)
    parser.add_argument('--first-seed', type=int, default=0,
                        help='seeds count up from here; gate G2 uses 100, which no tuning used')
    parser.add_argument('--output', type=pathlib.Path, default=pathlib.Path('build/runs/faults'))
    args = parser.parse_args()
    names = args.faults.split(',')
    unknown = set(names) - set(faults.FAULTS)
    if unknown:
        parser.error(f'unknown faults: {", ".join(sorted(unknown))}')
    rows = []
    for name in names:
        count = 10 if len(faults.FAULTS[name].steps) > 5 else 5
        seeds = range(args.first_seed, args.first_seed + count)
        rows += run_fault(name, seeds, args)
        with (ROOT / args.output / 'faults.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=FIELDS)
            writer.writeheader()
            writer.writerows(rows)
        report = summary(rows)
        (ROOT / args.output / 'faults.json').write_text(json.dumps(report, indent=2) + '\n')
        print(name, report['faults'][name], flush=True)
    print(f"{report['as_expected']} of {report['trials']} missions ended as expected")


if __name__ == '__main__':
    main()
