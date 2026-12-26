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
Write the evidence of a Gate 4 campaign from the output of run_p4_delivery.py.

One CSV row per seed, with the SHA-256 hash of its recording, and one JSON file with the figures
beside the planar-base baseline of Gate 2. A box counts as lost when the arms still hold it and it
is more than 0.6 m from the robot, or on the floor.
"""

import argparse
import csv
import hashlib
import json
import math
import pathlib
import statistics

DROPPED_Z_M = 0.5    # m, a box that ends lower lies on the floor
LIFTED_M = 0.05      # m above its start, a held box has left the table
HELD_M = 0.60        # m, a carried box stays closer than this to the pelvis
# The steps of a delivery, named as in the Gate 2 evidence, and two that only walking needs.
STEPS = ('walk_to_table', 'approach_box', 'pick', 'leave_table', 'walk_to_truck', 'approach_slot',
         'step_back_from_slot', 'place', 'leave_truck', 'lower_arms', 'check_delivery',
         'clear_truck', 'walk_to_start')
STEP_GROUPS = {'approaches': ('approach_box', 'approach_slot'),
               'walks': ('walk_to_table', 'walk_to_truck', 'walk_to_start'),
               'pick_and_place': ('pick', 'place')}
WORKSPACE = '/workspaces/humanoid-logistics/'    # where the container mounts a tree
PLANAR_CONDITIONS = ('planar base with an exact pose, two unknown obstacles per hall, '
                     'assisted grasp (docs/gates/G2_report.md)')


def wilson_interval(successes, trials, z=1.96):
    """Return the 95% interval of a rate, as the runner reports it."""
    if not trials:
        return (0.0, 0.0)
    share = successes / trials
    spread = z * math.sqrt(share * (1.0 - share) / trials + z * z / (4.0 * trials * trials))
    base = share + z * z / (2.0 * trials)
    scale = 1.0 + z * z / trials
    return (max(0.0, (base - spread) / scale), min(1.0, (base + spread) / scale))


def carry(report):
    """Return (lifted, lost): whether the box left the table, and whether the robot lost it."""
    start = report.get('box', {}).get('pose', [0.0] * 4)[2]
    lifted = False
    for step in report.get('steps', []):
        if step['arms'] != 'holding':
            continue
        box, robot = step['box'], step['robot']
        if not lifted:
            lifted = box[2] - start > LIFTED_M
        elif math.dist(box[:2], robot[:2]) > HELD_M or box[2] < DROPPED_Z_M:
            return True, True
    return lifted, False


def step_times(report):
    """Return the simulation time of each step [s]; a repeated step counts with its total time."""
    steps = [step for step in report.get('steps', []) if 'sim_s' in step]
    ends = [event['sim_s'] for event in report.get('events', []) if 'sim_s' in event]
    if not steps or not ends:
        return {}
    times = {}
    for step, following in zip(steps, [s['sim_s'] for s in steps[1:]] + [max(ends)]):
        times[step['step']] = times.get(step['step'], 0.0) + following - step['sim_s']
    return times


def group_medians(trials):
    """Return the median time per trial of each group of steps [s]."""
    return {name: round(statistics.median(
        sum(float(trial.get(f'{step}_s') or 0.0) for step in steps) for trial in trials), 1)
            for name, steps in STEP_GROUPS.items()} if trials else None


def sha256(path):
    """Return the SHA-256 hash of a file."""
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()


def row(record, folder, tree):
    """Return the CSV row of one seed from its record and its trial report."""
    path = folder / 'delivery.json'
    report = json.loads(path.read_text()) if path.exists() else {}
    # The distance between the pose that the robot believes and the true one, at each step [cm].
    error = {step['step']: 100.0 * math.dist(step['believed'][:2], step['robot'][:2])
             for step in report.get('steps', []) if step.get('believed')}
    lifted, lost = carry(report)
    times = step_times(report)
    box = report.get('box') or {}
    bags = sorted(folder.glob('bags/*/*.mcap'))
    return {
        'seed': record['seed'], 'success': record['success'],
        'failure_code': record.get('failure_code', ''),
        'failure_reason': record.get('failure_reason', ''),
        'duration_s': record.get('duration_s'), 'placed_m': record.get('placed_m'),
        'walked_m': record.get('walked_m'), 'fell': record.get('fell', False),
        'dropped': record.get('dropped', False), 'lifted': lifted, 'lost_while_carrying': lost,
        'lowest_pelvis_m': record.get('lowest_pelvis_m'),
        'recoveries': sum(e['name'] == 'RECOVERY' for e in report.get('events', [])),
        'nav2_second_start': bool(record.get('nav2_completed_by_trial')),
        'box_kind': box.get('kind'), 'box_mass_kg': box.get('mass'),
        'amcl_error_at_pick_cm': round(error['pick'], 1) if 'pick' in error else None,
        'amcl_error_max_cm': round(max(error.values()), 1) if error else None,
        'brake_pushes': record.get('brake_pushes'), 'wall_s': record.get('wall_s'),
        **{f'{step}_s': round(times[step], 2) if step in times else None for step in STEPS},
        'bag': str(bags[0].relative_to(tree)) if bags else '',
        'sha256': sha256(bags[0]) if bags else '',
    }


def figures(rows):
    """Return the figures of a campaign from its CSV rows."""
    delivered = [r for r in rows if r['success']]
    carried = sum(r['lifted'] for r in rows)
    lost = sum(r['lost_while_carrying'] for r in rows)
    falls = sum(bool(r['fell']) for r in rows)
    walked = sum(r['walked_m'] or 0.0 for r in rows)
    codes = {}
    for r in rows:
        if not r['success']:
            code = r['failure_code'] or 'UNKNOWN'
            codes[code] = codes.get(code, 0) + 1

    def spread(key, among, digits):
        values = [r[key] for r in among if r[key] is not None]
        if not values:
            return None
        return {'median': round(statistics.median(values), digits),
                'min': round(min(values), digits), 'max': round(max(values), digits)}

    return {
        'trials': len(rows), 'delivered': len(delivered),
        'success_rate': len(delivered) / len(rows),
        'success_rate_95': [round(v, 3) for v in wilson_interval(len(delivered), len(rows))],
        'failures_by_code': codes,
        'carried': carried, 'lost_while_carrying': lost,
        'loss_rate_95': [round(v, 3) for v in wilson_interval(lost, carried)],
        'falls': falls, 'walked_m': round(walked, 1),
        'falls_per_100_m': round(100.0 * falls / walked, 3) if walked else None,
        # Without a fall, three expected falls are the 95% upper bound of the distance walked.
        'falls_per_100_m_95_upper': round(300.0 / walked, 3) if walked and not falls else None,
        'duration_s': spread('duration_s', delivered, 1),
        'step_groups_median_s': group_medians(delivered),
        'placed_m': spread('placed_m', delivered, 4),
        'amcl_error_at_pick_cm': spread('amcl_error_at_pick_cm', rows, 1),
        'box_mass_kg': spread('box_mass_kg', rows, 3),
        'recoveries': sum(r['recoveries'] for r in rows),
        'seeds_with_recovery': [r['seed'] for r in rows if r['recoveries']],
        'seeds_with_nav2_second_start': [r['seed'] for r in rows if r['nav2_second_start']],
    }


def planar_baseline(path, shown):
    """Return the figures of the Gate 2 deliveries on the planar base."""
    with path.open(newline='') as stream:
        trials = list(csv.DictReader(stream))
    masses = [float(t['box_mass_kg']) for t in trials]
    return {
        'evidence': shown, 'conditions': PLANAR_CONDITIONS, 'trials': len(trials),
        'delivered': sum(t['success'] == 'True' for t in trials),
        'dropped': sum('DROP' in t['failure_reason'] for t in trials),
        'falls': 0, 'falls_note': 'the planar base is held by virtual joints and cannot fall',
        'median_duration_s': round(statistics.median(
            float(t['mission_sim_s']) for t in trials), 1),
        'step_groups_median_s': group_medians(trials),
        'box_mass_kg': [min(masses), max(masses)],
    }


def main():
    """Write NAME.csv and NAME.json and print the figures."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    parser.add_argument('campaign', type=pathlib.Path, help='output of run_p4_delivery.py')
    parser.add_argument('--output', type=pathlib.Path, required=True, help='evidence directory')
    parser.add_argument('--name', default='g4_delivery')
    parser.add_argument('--planar-csv', type=pathlib.Path,
                        default=pathlib.Path('docs/gates/evidence/p2/g2_delivery.csv'))
    args = parser.parse_args()
    campaign = args.campaign.resolve()
    tree = campaign.parents[1]     # the campaign writes to TREE/build/NAME
    summary = json.loads((campaign / 'summary.json').read_text())
    config = json.loads((campaign / 'config.json').read_text())
    config = {key: value.replace(WORKSPACE, '') if isinstance(value, str) else value
              for key, value in config.items()}
    rows = [row(record, campaign / f"seed_{record['seed']}", tree)
            for record in summary['records']]
    source = tree / 'build' / 'source_hash.txt'
    hashes = source.read_text().split() if source.exists() else [None, None]
    args.output.mkdir(parents=True, exist_ok=True)
    with (args.output / f'{args.name}.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    result = {
        'base_commit': hashes[0], 'source_sha256': hashes[1],
        'campaign': str(campaign.relative_to(tree)), 'config': config,
        'g4_pass': summary['g4_pass'], 'figures': figures(rows),
        'planar_baseline': planar_baseline(args.planar_csv, str(args.planar_csv)),
    }
    (args.output / f'{args.name}.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
