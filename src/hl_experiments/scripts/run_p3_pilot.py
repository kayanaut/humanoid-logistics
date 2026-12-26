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

"""Run three isolated local P3 Gazebo pilots and save per-trial timing and MCAP paths."""

import argparse
import datetime
import json
import math
import os
import pathlib
import signal
import subprocess
import time

from p3_profiles import PROFILES, RELEASING
import psutil


def projected_batch_wall_s(durations_s, workers):
    """Estimate batch wall time with a longest-first greedy worker schedule."""
    if workers < 1:
        raise ValueError('worker count must be positive')
    durations = tuple(durations_s)
    if any(not math.isfinite(duration) or duration < 0.0 for duration in durations):
        raise ValueError('trial durations must be finite and non-negative')
    if not durations:
        return None
    loads = [0.0] * workers
    for duration in sorted(durations, reverse=True):
        worker = min(range(workers), key=loads.__getitem__)
        loads[worker] += duration
    return max(loads, default=0.0)


def remember_children(process, remembered):
    """Keep handles for ROS nodes that launch in their own process groups."""
    try:
        children = psutil.Process(process.pid).children(recursive=True)
    except (psutil.NoSuchProcess, psutil.AccessDenied):
        return
    for child in children:
        remembered.setdefault(child.pid, child)


def terminate_group(process, timeout=45.0, remembered=None):
    remembered = remembered if remembered is not None else {}
    remember_children(process, remembered)
    if process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.wait()
    remember_children(process, remembered)
    survivors = []
    for child in reversed(tuple(remembered.values())):
        try:
            if child.is_running() and child.status() != psutil.STATUS_ZOMBIE:
                child.terminate()
                survivors.append(child)
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            continue
    _, alive = psutil.wait_procs(survivors, timeout=10)
    for child in alive:
        try:
            child.kill()
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            pass
    if alive:
        psutil.wait_procs(alive, timeout=5)


def marker(path, prefix):
    if not path.exists():
        return None
    for line in path.read_text(errors='replace').splitlines():
        if line.startswith(prefix + ' '):
            try:
                return json.loads(line[len(prefix) + 1:])
            except json.JSONDecodeError:
                return {'raw': line}
    return None


def run_trial(index, args):
    folder = args.output / f'trial_{index:02d}'
    folder.mkdir(parents=True, exist_ok=True)
    process_log = folder / 'gazebo_launch.log'
    command_log = folder / 'commands.log'
    monitor_log = folder / 'monitor.log'
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(args.domain_base + index)
    env['GZ_PARTITION'] = f'p3_local_{index:02d}'
    launch_command = [
        'ros2', 'launch', 'hl_bringup', 'p3.launch.py',
        'record_output:=' + str(folder / 'bags'),
        'record_label:=' + f'p3_trial_{index:02d}',
        'seed:=' + str(index),
    ]
    launch_overrides = getattr(args, 'launch_args', {})
    launch_command.extend(f'{name}:={value}' for name, value in launch_overrides.items())
    start_wall = time.monotonic()
    start_utc = datetime.datetime.now(datetime.timezone.utc).isoformat()
    with process_log.open('w') as launch_stream:
        launch = subprocess.Popen(launch_command, env=env, stdout=launch_stream,
                                  stderr=subprocess.STDOUT, start_new_session=True)
    monitor_command = [
        'ros2', 'run', 'hl_experiments', 'p3_monitor.py', '--output', str(folder),
        '--ros-args', '-p', 'use_sim_time:=true', '-p',
        'ground_truth_required:=true', '-p',
        'ground_truth_topic:=' + (
            '/odom' if launch_overrides.get('state_estimator') == 'ground_truth' else
            '/hl/p3/ground_truth/odom'),
    ]
    with monitor_log.open('w') as monitor_stream:
        monitor = subprocess.Popen(monitor_command, env=env, stdout=monitor_stream,
                                   stderr=subprocess.STDOUT, start_new_session=True)
    sequence_command = [
        'ros2', 'run', 'hl_experiments', 'p3_command_sequence.py', '--profile', args.profile,
        '--output', str(folder / 'commands.csv'), '--ready-timeout', str(args.ready_timeout),
    ]
    if args.profile in RELEASING:
        sequence_command.append('--require-support')
    sequence_command.extend(['--ros-args', '-p', 'use_sim_time:=true'])
    with command_log.open('w') as command_stream:
        sequence = subprocess.Popen(sequence_command, env=env, stdout=command_stream,
                                    stderr=subprocess.STDOUT, start_new_session=True)

    launch_children = {}
    monitor_children = {}
    sequence_children = {}
    remember_children(launch, launch_children)
    remember_children(monitor, monitor_children)
    remember_children(sequence, sequence_children)
    fall_seen = False
    ready_wall_from_launch = None
    deadline = start_wall + args.timeout_wall
    while sequence.poll() is None and launch.poll() is None and time.monotonic() < deadline:
        remember_children(launch, launch_children)
        remember_children(monitor, monitor_children)
        remember_children(sequence, sequence_children)
        time.sleep(0.25)
        if ready_wall_from_launch is None and marker(command_log, 'P3_READY'):
            ready_wall_from_launch = time.monotonic() - start_wall
        if monitor_log.exists() and 'P3_FALL ' in monitor_log.read_text(errors='replace'):
            fall_seen = True
            terminate_group(sequence, timeout=5.0)
            break
    timed_out = time.monotonic() >= deadline
    if sequence.poll() is None:
        terminate_group(sequence, timeout=5.0, remembered=sequence_children)
    done_wall = time.monotonic()
    terminate_group(monitor, timeout=10.0, remembered=monitor_children)
    terminate_group(launch, timeout=45.0, remembered=launch_children)
    end_wall = time.monotonic()

    ready = marker(command_log, 'P3_READY')
    complete = marker(command_log, 'P3_SEQUENCE_DONE')
    fall = marker(command_log, 'P3_FALL')
    metrics_path = folder / 'metrics.json'
    metrics = json.loads(metrics_path.read_text()) if metrics_path.exists() else {}
    bag_root = folder / 'bags'
    bag_paths = sorted(str(path) for path in bag_root.glob('*')
                       if path.is_dir() and (path / 'metadata.yaml').exists())
    sequence_wall = (complete.get('wall_elapsed_s') if complete else
                     fall.get('wall_elapsed_s') if fall else None)
    active_sim = (complete.get('active_sim_s') if complete else
                  fall.get('sim_time_s') if fall else metrics.get('active_sim_time_s'))
    startup_wall = ready.get('startup_wall_s') if ready else None
    active_wall = (max(0.0, sequence_wall - startup_wall)
                   if sequence_wall and startup_wall else None)
    if active_wall is None and fall_seen and startup_wall is not None:
        active_wall = max(0.0, (done_wall - start_wall) - startup_wall)
    result = {
        'trial': index,
        'profile': args.profile,
        'launch_args': launch_overrides,
        'result': 'fall' if fall_seen or fall or metrics.get('fall_count', 0) else
                  'timeout' if timed_out else 'complete' if complete else 'infrastructure_failure',
        'wall_start_utc': start_utc,
        'startup_wall_s': round(ready_wall_from_launch, 3)
        if ready_wall_from_launch is not None else startup_wall,
        'active_sim_time_s': active_sim,
        'active_wall_s': active_wall,
        'fall_sim_time_s': fall.get('sim_time_s') if fall else metrics.get('fall_sim_time_s'),
        'shutdown_wall_s': round(max(0.0, end_wall - done_wall), 3),
        'total_wall_s': round(end_wall - start_wall, 3),
        'real_time_factor': active_sim / active_wall if active_sim and active_wall else None,
        'mcap_path': bag_paths[0] if len(bag_paths) == 1 else None,
        'mcap_candidates': bag_paths,
        'commands_csv': str(folder / 'commands.csv'),
        'metrics': metrics,
        'logs': {'gazebo': str(process_log), 'commands': str(command_log),
                 'monitor': str(monitor_log)},
        'ros_domain_id': int(env['ROS_DOMAIN_ID']),
        'gz_partition': env['GZ_PARTITION'],
    }
    (folder / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trials', type=int, default=3)
    parser.add_argument('--profile', choices=tuple(PROFILES), default='pilot')
    parser.add_argument('--output', type=pathlib.Path,
                        default=pathlib.Path('data/p3/pilot'))
    parser.add_argument('--domain-base', type=int, default=100)
    parser.add_argument('--timeout-wall', type=float, default=600.0)
    parser.add_argument('--ready-timeout', type=float, default=120.0)
    parser.add_argument('--slurm-queue-s', type=float,
                        help='Measured Slurm queue delay to add to the four-worker projection')
    parser.add_argument('--launch-arg', action='append', default=[], metavar='NAME=VALUE',
                        help='Forward a single experiment override to p3.launch.py')
    args = parser.parse_args(argv)
    if args.trials < 1:
        parser.error('--trials must be positive')
    if args.slurm_queue_s is not None and (
            not math.isfinite(args.slurm_queue_s) or args.slurm_queue_s < 0.0):
        parser.error('--slurm-queue-s must be finite and non-negative')
    args.launch_args = {}
    for item in args.launch_arg:
        name, separator, value = item.partition('=')
        # ros2 launch ignores a name it does not know, such as 'posture:' from 'posture:=x'.
        if (not separator or not name or name.endswith(':') or not value
                or name in args.launch_args):
            parser.error(f'invalid or duplicate --launch-arg: {item!r}')
        args.launch_args[name] = value
    args.output.mkdir(parents=True, exist_ok=True)
    results = [run_trial(index, args) for index in range(args.trials)]
    durations = [item['total_wall_s'] for item in results if item['result'] == 'complete']
    local_two_workers_s = projected_batch_wall_s(durations, 2)
    slurm_four_workers_compute_s = projected_batch_wall_s(durations, 4)
    summary = {
        'profile': args.profile,
        'trials_requested': args.trials,
        'trials_recorded': len(results),
        'trials_completed': sum(item['result'] in ('complete', 'fall') for item in results),
        'results': results,
        'wall_total_s': sum(item['total_wall_s'] for item in results),
        'batch_estimates': {
            'method': 'longest-first greedy assignment using observed total trial wall times',
            'completed_trial_samples': len(durations),
            'local_2_worker_wall_s': local_two_workers_s,
            'slurm_4_worker_compute_wall_s': slurm_four_workers_compute_s,
            'slurm_queue_wall_s': args.slurm_queue_s,
            'slurm_4_worker_elapsed_wall_s': (
                slurm_four_workers_compute_s + args.slurm_queue_s
                if args.slurm_queue_s is not None and
                slurm_four_workers_compute_s is not None else None),
            'slurm_runtime_validated': False,
        },
    }
    summary_path = args.output / 'campaign.json'
    summary_path.write_text(json.dumps(summary, indent=2) + '\n')
    print(summary_path)
    failed = ('timeout', 'infrastructure_failure')
    return 1 if any(item['result'] in failed for item in results) else 0


if __name__ == '__main__':
    raise SystemExit(main())
