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

"""Summarize serial or array trials without pooling unequal seed sets or snapshots."""

from collections import Counter
import json
import math
from pathlib import Path
import statistics


def _percentile(values, p):
    return sorted(values)[math.ceil(p * len(values)) - 1] if values else None


def _interval(p, n):
    z = 1.96
    center = p + z**2 / (2 * n)
    half = z * math.sqrt(p * (1 - p) / n + z**2 / (4 * n**2))
    return [max(0., (center - half) / (1 + z**2 / n)),
            min(1., (center + half) / (1 + z**2 / n))]


def _exists(root, value):
    return bool(value) and (root / value).is_file() and (root / value).stat().st_size > 0


def summarize(rows, seeds, elapsed, snapshot, root=Path('.')):
    """Count missing or invalid tasks as failures and weight each seed equally."""
    by_seed = {row['seed']: row for row in rows}
    duplicates = {seed for seed, n in Counter(r['seed'] for r in rows).items() if n > 1}
    bags = Counter((root / r['bag']).resolve() for r in rows if r.get('bag'))
    valid = []
    missing = []
    for seed in seeds:
        r = by_seed.get(seed)
        if (not r or seed in duplicates or r.get('snapshot_id') != snapshot or
                not r.get('evidence_complete') or r.get('worker_error') or
                not all(_exists(root, r[key]) for key in ('log', 'bag', 'action_output_file')) or
                bags[(root / r['bag']).resolve()] != 1 or
                (not r['grasp_only'] and not _exists(root, r['kpi']))):
            missing.append(seed)
        else:
            valid.append(r)
    count = len(seeds)
    successes = sum(r['success'] for r in valid)
    rate = successes / count
    report = {
        'seeds': seeds, 'snapshot_id': snapshot, 'trial_count': len(rows),
        'successes': successes, 'success_rate': rate,
        'success_rate_wilson_95': _interval(rate, count),
        'elapsed_s': round(elapsed, 3),
        'trials_per_hour': round(len(valid) * 3600 / elapsed, 3) if elapsed else None,
        'complete_trial_evidence_count': len(valid),
        'infrastructure_failures': len(missing), 'infrastructure_failure_seeds': missing,
        'failure_stages': dict(Counter(r['failure_stage'] for r in rows if not r['success'])),
        'terminal_states': dict(Counter(r['state'] for r in valid)),
        'safety_stops': sum(bool(r.get('estop_engaged')) for r in valid),
        'time_medians_s': {},
    }
    for key in ('startup_s', 'detection_s', 'ik_s', 'planning_s', 'execution_s',
                'shutdown_s', 'wall_s', 'queue_time_s', 'mission_cycle_s', 'mission_sim_s'):
        samples = [r['timings'][key] for r in valid if key in r['timings']]
        if samples:
            report['time_medians_s'][key] = statistics.median(samples)
    factors = [r['real_time_factor'] for r in valid if 'real_time_factor' in r]
    report['real_time_factor_median'] = statistics.median(factors) if factors else None
    report['real_time_factor_min'] = min(factors) if factors else None
    steps = [r['steps_sim_s'] for r in valid if r.get('success') and r.get('steps_sim_s')]
    if steps:
        # Over the successful missions: a failed one ends early and would shorten the median.
        report['step_medians_sim_s'] = {
            step: round(statistics.median(s[step] for s in steps if step in s), 2)
            for step in dict.fromkeys(name for s in steps for name in s)}
        times = [r['timings']['mission_sim_s'] for r in valid
                 if r.get('success') and 'mission_sim_s' in r['timings']]
        report['mission_sim_s'] = {'median': statistics.median(times),
                                   'p90': _percentile(times, .9), 'max': max(times)}
    broken = [r for r in valid if r.get('fault')]
    if broken:
        report['faults'] = {
            name: {'trials': n, 'ended_as_expected': sum(
                r['fault'] == name and bool(r['as_expected']) for r in broken)}
            for name, n in Counter(r['fault'] for r in broken).items()}
    report['forced_shutdowns'] = sum(bool(r.get('forced_shutdown')) for r in rows)
    for key in ('pose_error_median_m', 'pose_yaw_error_median_deg'):
        values = [r[key] for r in valid if key in r]
        report[key] = statistics.median(values) if values else None
        report[key.replace('median', 'p90')] = _percentile(values, .9)
    profile = all(
        r.get('mission', 'stationary') == 'stationary'
        and r['grasp_mode'] == 'assisted' and r['object_source'] == 'fiducial'
        and r['camera'] and r['lidar'] and not r['grasp_only']
        and r.get('state') in ('SUCCEEDED', 'FAILED', 'CANCELED')
        and 'pose_error_median_m' in r and 'pose_yaw_error_median_deg' in r
        for r in valid)
    report['g1_campaign_pass'] = bool(
        snapshot and profile and not missing and len(rows) == count
        and sorted(seeds) == list(range(50)) and successes >= 45
        and report['pose_error_median_m'] <= .02
        and report['pose_yaw_error_median_deg'] <= 5.)
    return report


def compare(report, baseline):
    rows = report['trials']
    reference = baseline['trials']
    if (baseline['snapshot_id'] != report['snapshot_id'] or baseline['workers'] != 1
            or sorted(r['seed'] for r in reference) != sorted(report['seeds'])):
        raise ValueError('comparison requires the same seeds and frozen serial baseline')
    elapsed = baseline.get('campaign_elapsed_s', baseline.get('elapsed_s'))
    report['serial_baseline_s'] = elapsed
    report['speedup_vs_serial'] = round(elapsed / report['elapsed_s'], 3)

    def outcomes(group):
        return {r['seed']: (r['state'], r['failure_stage']) for r in group}

    report['outcomes_match_serial'] = (
        not report['infrastructure_failures'] and not baseline['infrastructure_failures']
        and outcomes(rows) == outcomes(reference))


def write_report(folder, report):
    summary = {k: v for k, v in report.items() if k not in ('tasks', 'trials')}
    (folder / 'kpi_report.json').write_text(json.dumps(summary, indent=2) + '\n')
    lines = [
        '# Campaign results', '',
        f"{report['successes']} of {len(report['seeds'])} trials succeeded in "
        f"{report['elapsed_s']} s. The run produced {report['complete_trial_evidence_count']} "
        f"complete records and {report['infrastructure_failures']} infrastructure failures.", '',
        f"Throughput reached {report['trials_per_hour']} recorded trials per hour.", '',
    ]
    if report['pose_error_median_m'] is not None:
        lines += ['Median fiducial errors across seeds were '
                  f"{report['pose_error_median_m'] * 1000:.3f} mm and "
                  f"{report['pose_yaw_error_median_deg']:.3f}°.", '']
    lines += ['| Seed | Outcome | Stage | Wall time (s) | MCAP |',
              '|---:|---|---|---:|---|']
    for row in report['trials']:
        lines.append(f"| {row['seed']} | {row['state'] or row.get('action_status', 'UNKNOWN')} | "
                     f"{row['failure_stage']} | {row['timings']['wall_s']} | "
                     f"`{row['bag']}` |")
    (folder / 'kpi_report.md').write_text('\n'.join(lines) + '\n')
