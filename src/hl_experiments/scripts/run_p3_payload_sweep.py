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
Walk a fixed command sequence with the carry posture and growing box masses (roadmap WP4.1).

Each condition is one batch of run_p3_pilot.py with the 'envelope' profile: forward, backward,
both sides, both turns and stops, without navigation. The first condition walks as in Gate 3,
without a box, so that the posture and the mass can be told apart.
"""

import argparse
import csv
import json
import math
import pathlib

import run_p3_pilot

SETTLE_S = 2.0      # the start of each command is a transient and does not count
# (vx [m/s], vy [m/s], wz [rad/s]) of the sequence, and the axis that each one is judged on.
COMMANDS = {
    'stop': ((0.0, 0.0, 0.0), 0), 'forward': ((0.4, 0.0, 0.0), 0),
    'backward': ((-0.2, 0.0, 0.0), 0), 'left': ((0.0, 0.2, 0.0), 1),
    'right': ((0.0, -0.2, 0.0), 1), 'turn_left': ((0.0, 0.0, 0.3), 2),
    'turn_right': ((0.0, 0.0, -0.3), 2),
}


def conditions(masses, posture='carry'):
    """Return (name, posture, mass) for the Gate 3 posture and then every carried mass [kg]."""
    return [('walk', 'p3_walk', 0.0)] + [(f'{posture}_{mass:g}kg', posture, mass)
                                         for mass in masses]


def pilot_arguments(posture, mass, folder, trials, domain_base):
    """Return the run_p3_pilot.py arguments of one condition."""
    return ['--profile', 'envelope', '--trials', str(trials), '--output', str(folder),
            '--domain-base', str(domain_base),
            '--launch-arg', f'posture={posture}', '--launch-arg', f'payload_mass={mass}']


def response(rows):
    """
    Return the mean achieved speed per command, on its own axis, from monitor rows.

    Only rows after the support release count, and each command loses its first SETTLE_S.
    The stop entry is the forward speed at a zero command: the drift.
    """
    sums = {name: [0.0, 0] for name in COMMANDS}
    command, since = None, 0.0
    for row in rows:
        if row['supported'] != 'False':
            continue
        sent = tuple(round(float(row[key]), 3)
                     for key in ('cmd_vx_m_s', 'cmd_vy_m_s', 'cmd_wz_rad_s'))
        time_s = float(row['sim_time_s'])
        if sent != command:
            command, since = sent, time_s
        if time_s - since < SETTLE_S:
            continue
        for name, (expected, axis) in COMMANDS.items():
            if sent == expected:
                actual = row[('actual_vx_m_s', 'actual_vy_m_s', 'actual_wz_rad_s')[axis]]
                sums[name][0] += float(actual)
                sums[name][1] += 1
    return {name: total / count if count else None for name, (total, count) in sums.items()}


def condition_row(name, mass, results, rows):
    """Summarize the trials of one condition; values stay None when nothing recorded them."""
    metrics = [result.get('metrics', {}) for result in results]

    def largest(key):
        values = [item[key] for item in metrics if item.get(key) is not None]
        return max(values) if values else None

    squared = samples = 0.0
    for item in metrics:
        count = item.get('averaged_velocity_tracking_samples', 0)
        rmse = item.get('averaged_velocity_rmse_xy_m_s')
        if count and rmse is not None:
            squared += rmse ** 2 * count
            samples += count
    return {
        'condition': name,
        'payload_mass_kg': mass,
        'trials': len(results),
        'completed': sum(result['result'] == 'complete' for result in results),
        'falls': sum(item.get('fall_count', 0) for item in metrics),
        'averaged_velocity_rmse_xy_m_s': math.sqrt(squared / samples) if samples else None,
        'response': response(rows),
        'max_abs_roll_rad': largest('max_abs_roll_rad'),
        'max_abs_pitch_rad': largest('max_abs_pitch_rad'),
        'hal_saturated_joint_samples': sum(
            item.get('hal_saturated_joint_samples', 0) for item in metrics),
    }


def table(rows):
    """Format the rows for the terminal; speeds in m/s, turns in rad/s."""
    def number(value, digits=2):
        return '-' if value is None else f'{value:.{digits}f}'

    lines = ['condition     done falls rmse_1s | fwd 0.40 back -0.20 left 0.20 right -0.20 '
             'turns 0.30/-0.30 | drift | saturated']
    for row in rows:
        got = row['response']
        lines.append(
            f"{row['condition']:<13} {row['completed']}/{row['trials']} {row['falls']:>4}"
            f" {number(row['averaged_velocity_rmse_xy_m_s'], 3):>7} |"
            f" {number(got['forward']):>7} {number(got['backward']):>9}"
            f" {number(got['left']):>9} {number(got['right']):>11}"
            f" {number(got['turn_left']):>8}/{number(got['turn_right'])} |"
            f" {number(got['stop']):>5} | {row['hal_saturated_joint_samples']}")
    return '\n'.join(lines)


def monitor_rows(folder):
    """Return the monitor rows of every trial, one trial after the other."""
    rows = []
    for path in sorted(folder.glob('trial_*/metrics.csv')):
        with path.open() as stream:
            rows.extend(csv.DictReader(stream))
    return rows


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mass', type=float, action='append', metavar='KG',
                        help='box mass to carry; repeat it; default 0, 0.5, 1, 1.5 and 2 kg')
    parser.add_argument('--posture', choices=('carry', 'carry_close'), default='carry',
                        help='how the arms hold the box: as the delivery does, or close')
    parser.add_argument('--trials', type=int, default=3, help='sequences per condition')
    parser.add_argument('--output', type=pathlib.Path, default=pathlib.Path('data/p4/payload'))
    parser.add_argument('--domain-base', type=int, default=150)
    args = parser.parse_args(argv)
    masses = args.mass if args.mass is not None else [0.0, 0.5, 1.0, 1.5, 2.0]

    rows = []
    args.output.mkdir(parents=True, exist_ok=True)
    for index, (name, posture, mass) in enumerate(conditions(masses, args.posture)):
        folder = args.output / name
        run_p3_pilot.main(pilot_arguments(
            posture, mass, folder, args.trials, args.domain_base + index * args.trials))
        results = json.loads((folder / 'campaign.json').read_text())['results']
        rows.append(condition_row(name, mass, results, monitor_rows(folder)))
        (args.output / 'payload_sweep.json').write_text(json.dumps(rows, indent=2) + '\n')
        print(table(rows), flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
