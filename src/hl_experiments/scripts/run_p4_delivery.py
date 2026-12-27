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
Run a campaign of walking deliveries, two at a time, and report it (Gate 4).

Each seed runs once, in its own Gazebo. The camera sees the box, AMCL and the EKF place the robot,
and p4_delivery_trial.py drives the mission. A delivery counts only when the mission says so and
the true box stands within 5 cm of its slot. Every failure counts, also one before the mission
starts. An interrupted campaign continues with the seeds that have not started.
"""

import argparse
import concurrent.futures
import json
import math
import os
import pathlib
import queue
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory
from run_p3_navigation import remember_children, terminate_group

PLACED_M = 0.05          # m, the largest distance of the true box from its slot
FALLEN_PELVIS_M = 0.4    # m, a lower pelvis means that the robot fell
DROPPED_Z_M = 0.5        # m, a box that ends lower lies on the floor
GATE = 0.70              # share of the trials that Gate 4 asks for


def launch_command(args, seed, folder):
    """Return the launch of one delivery, without a viewer and with its own recording."""
    return [
        'ros2', 'launch', 'hl_bringup', 'sim.launch.py', 'locomotion_mode:=dynamic',
        f'state_estimator:={args.state_estimator}', f'localization:={args.localization}',
        f'scenario:={args.scenario}', f'seed:={seed}', 'headless:=true', 'camera:=true',
        'lidar:=true', 'foxglove:=false', 'mission_stack:=true', 'mission:=deliver_box',
        'navigation:=true', 'navigation_shaping:=true', 'lift_m:=0.14',
        'object_source:=fiducial', 'groot2:=false', f'grasp_mode:={args.grasp_mode}',
        f'grasp_assist:={str(args.grasp_mode == "assisted").lower()}',
        f'kpi_output:={folder / "kpi"}', 'record:=true',
        f'record_profile:={args.record_profile}', f'record_label:=p4_{seed}',
        f'record_output:={folder / "bags"}', f'navigation_params:={args.nav_params}',
    ]


def wilson_interval(successes, trials, z=1.96):
    """Return the 95% interval of a success rate."""
    if not trials:
        return (0.0, 0.0)
    share = successes / trials
    spread = z * math.sqrt(share * (1.0 - share) / trials + z * z / (4.0 * trials * trials))
    base = share + z * z / (2.0 * trials)
    scale = 1.0 + z * z / trials
    return (max(0.0, (base - spread) / scale), min(1.0, (base + spread) / scale))


def judge(seed, report):
    """Turn the report of p4_delivery_trial.py into the record of one trial."""
    if report is None:
        return {'seed': seed, 'success': False, 'mission_success': False,
                'failure_code': 'NO_REPORT', 'failure_reason': 'the trial wrote no report'}
    result = report.get('result', {})
    box, slot = report.get('box_at_end'), report.get('slot_pose')
    placed_m = (math.dist(box[:3], slot[:3]) if box and slot else None)
    said = bool(result.get('success'))
    record = {
        'seed': seed,
        'success': said and placed_m is not None and placed_m <= PLACED_M,
        'mission_success': said,
        'failure_code': result.get('failure_code', ''),
        'failure_reason': result.get('failure_reason', ''),
        'duration_s': result.get('duration_s'),
        'placed_m': None if placed_m is None else round(placed_m, 4),
        'box_end_z_m': box[2] if box else None,
        'walked_m': report.get('walked_m'),
        'lowest_pelvis_m': report.get('lowest_pelvis_m'),
        'brake_pushes': len(report.get('brake_pushes_sim_s', [])),
        'nav2_completed_by_trial': report.get('nav2_completed_by_trial', []),
    }
    if said and not record['success']:
        record['failure_code'] = 'MISPLACED'
        record['failure_reason'] = f'the mission succeeded, but the box stands {placed_m} m away'
    lowest = record['lowest_pelvis_m']
    record['fell'] = result.get('failure_code') == 'FELL' or (
        lowest is not None and lowest < FALLEN_PELVIS_M)
    record['dropped'] = result.get('failure_code') == 'DROP' or (
        box is not None and box[2] < DROPPED_Z_M)
    return record


def summarize(records, trials, picked=False):
    """Return the campaign figures; a trial without a record has not run yet."""
    delivered = sum(record['success'] for record in records)
    codes = {}
    for record in records:
        if not record['success']:
            code = record.get('failure_code') or 'UNKNOWN'
            codes[code] = codes.get(code, 0) + 1
    walked = sum(record.get('walked_m') or 0.0 for record in records)
    falls = sum(bool(record.get('fell')) for record in records)
    times = sorted(r['duration_s'] for r in records if r['success'] and r.get('duration_s'))
    low, high = wilson_interval(delivered, len(records))
    return {
        'trials': trials, 'finished': len(records), 'delivered': delivered,
        'success_rate': delivered / len(records) if records else 0.0,
        'success_rate_95': [round(low, 3), round(high, 3)],
        'failures_by_code': codes,
        'dropped': sum(bool(record.get('dropped')) for record in records),
        'falls': falls, 'walked_m': round(walked, 1),
        'falls_per_100_m': round(100.0 * falls / walked, 3) if walked else None,
        'median_duration_s': times[len(times) // 2] if times else None,
        # Seeds picked on purpose say nothing about the success rate, so they decide no gate.
        'g4_pass': None if picked else (
            len(records) == trials and delivered >= math.ceil(GATE * trials)),
    }


def read_json(path):
    try:
        return json.loads(path.read_text())
    except (OSError, json.JSONDecodeError):
        return None


def run_trial(args, seed, slot):
    """Run one delivery in its own domain; write and return its record."""
    folder = args.output / f'seed_{seed}'
    done = read_json(folder / 'result.json')
    if done is not None:
        return done
    if (folder / 'started').exists():       # the runner was stopped: never run a seed twice
        record = judge(seed, None)
        record['failure_code'] = 'INTERRUPTED'
        (folder / 'result.json').write_text(json.dumps(record, indent=2) + '\n')
        return record
    folder.mkdir(parents=True, exist_ok=True)
    (folder / 'started').write_text('')
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain_id + slot),
               GZ_PARTITION=f'p4_{seed}')
    started = time.monotonic()
    with (folder / 'launch.log').open('w') as stream:
        launch = subprocess.Popen(launch_command(args, seed, folder), env=env, stdout=stream,
                                  stderr=subprocess.STDOUT, start_new_session=True)
    with (folder / 'trial.log').open('w') as stream:
        trial = subprocess.Popen(
            ['ros2', 'run', 'hl_experiments', 'p4_delivery_trial.py', '--output',
             str(folder / 'delivery.json'), '--object-source', 'fiducial', '--grasp-mode',
             args.grasp_mode, '--ros-args', '-p', 'use_sim_time:=true'],
            env=env, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
    children = {}
    deadline = started + args.timeout_wall
    while trial.poll() is None and launch.poll() is None and time.monotonic() < deadline:
        remember_children(launch, children)
        time.sleep(1.0)
    terminate_group(trial, timeout=10.0)
    terminate_group(launch, timeout=45.0, remembered=children)
    record = judge(seed, read_json(folder / 'delivery.json'))
    record['wall_s'] = round(time.monotonic() - started, 1)
    (folder / 'result.json').write_text(json.dumps(record, indent=2) + '\n')
    return record


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--output', type=pathlib.Path, required=True)
    parser.add_argument('--trials', type=int, default=50)
    parser.add_argument('--seed', type=int, default=800, help='the first seed')
    parser.add_argument('--seeds', type=int, nargs='+',
                        help='run these seeds instead of --seed and --trials')
    parser.add_argument('--parallel', type=int, default=2, help='simulators at once')
    parser.add_argument('--scenario', default='p4_warehouse')
    parser.add_argument('--localization', choices=('amcl', 'none'), default='amcl')
    parser.add_argument('--state-estimator', choices=('ekf', 'ground_truth'), default='ekf')
    parser.add_argument('--nav-params', help='Nav2 file; default: that of the walking robot')
    parser.add_argument('--record-profile', default='p4', help='p4 keeps the LiDAR cloud')
    parser.add_argument('--grasp-mode', choices=('assisted', 'physics'), default='assisted',
                        help='physics holds the box by friction alone')
    parser.add_argument('--domain-id', type=int, default=80, help='of the first simulator')
    parser.add_argument('--timeout-wall', type=float, default=2400.0, help='s, of one trial')
    args = parser.parse_args(argv)
    args.output = args.output.resolve()
    if args.seeds:
        if len(set(args.seeds)) != len(args.seeds):
            parser.error('--seeds names a seed twice')
        args.seed, args.trials = args.seeds[0], len(args.seeds)
    if not args.nav_params:
        args.nav_params = str(pathlib.Path(
            get_package_share_directory('hl_navigation')) / 'config' / 'nav2_p3.yaml')
    args.output.mkdir(parents=True, exist_ok=True)

    config = {name: str(value) if isinstance(value, pathlib.Path) else value
              for name, value in vars(args).items()
              if name != 'parallel' and value is not None}
    previous = read_json(args.output / 'config.json')
    if previous is not None and previous != config:
        parser.error(f'{args.output} holds a campaign with other settings')
    (args.output / 'config.json').write_text(json.dumps(config, indent=2) + '\n')

    slots = queue.Queue()
    for slot in range(args.parallel):
        slots.put(slot)

    def work(seed):
        slot = slots.get()
        try:
            record = run_trial(args, seed, slot)
            print(f'P4_TRIAL {seed} {"ok" if record["success"] else record["failure_code"]}',
                  flush=True)
            return record
        finally:
            slots.put(slot)

    records = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.parallel) as pool:
        seeds = args.seeds or range(args.seed, args.seed + args.trials)
        for record in pool.map(work, seeds):
            records.append(record)
            (args.output / 'summary.json').write_text(json.dumps(
                {**summarize(records, args.trials, bool(args.seeds)), 'records': records},
                indent=2) + '\n')
    figures = summarize(records, args.trials, bool(args.seeds))
    print('P4_CAMPAIGN_DONE ' + json.dumps(figures), flush=True)
    return 0 if figures['g4_pass'] or args.seeds else 1


if __name__ == '__main__':
    sys.exit(main())
