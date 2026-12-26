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

"""Run an isolated P3 Nav2 course with LiDAR, EKF odometry and per-run evidence."""

import argparse
import datetime
import json
import math
import os
import pathlib
import signal
import subprocess
import time
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
from p3_course import (course_summary, DEFAULT_COURSE, LIDAR_TIMEOUT_S, parse_waypoint,
                       spread)
from p3_tracking import AVERAGING_WINDOW_S
import psutil


def evaluate_course_gate(course_distance_m, turns, requested_trials, started_trials,
                         runs_per_trial, completed_runs, fall_count, velocity_rmse_m_s,
                         tracking_evidence_trials, minimum_rtf, rtf_evidence_trials,
                         mcap_evidence_trials):
    checks = {
        'course_is_at_least_20_m_with_4_turns': course_distance_m >= 20.0 and turns >= 4,
        'at_least_20_independent_course_trials': started_trials >= 20 and runs_per_trial == 1,
        'every_course_trial_completed': completed_runs >= requested_trials,
        'no_falls': fall_count == 0,
        'mcap_recording_for_every_trial': mcap_evidence_trials >= requested_trials,
        'averaged_velocity_rmse_below_0p1_m_s': velocity_rmse_m_s is not None and
        velocity_rmse_m_s < 0.1 and tracking_evidence_trials >= requested_trials,
        'minimum_rtf_at_least_0p5': minimum_rtf is not None and minimum_rtf >= 0.5 and
        rtf_evidence_trials >= requested_trials,
    }
    return checks


def evaluate_station_gate(requested_trials, started_trials, runs_per_trial, completed_runs,
                          fall_count, mcap_evidence_trials):
    attempted_runs = requested_trials * runs_per_trial
    success_rate = completed_runs / attempted_runs if attempted_runs else 0.0
    checks = {
        'at_least_20_independent_station_trials': started_trials >= 20 and runs_per_trial == 1,
        'no_falls': fall_count == 0,
        'mcap_recording_for_every_trial': mcap_evidence_trials >= requested_trials,
        'station_navigation_success_at_least_90_percent': success_rate >= 0.9,
    }
    return checks


def arrival_errors(navigation):
    """Return the ground-truth position errors [m] of every checked goal of one trial."""
    errors = []
    for goal in navigation.get('goal_results', ()):
        for item in goal.get('arrivals', (goal,)):
            if item.get('arrival_position_error_m') is not None:
                errors.append(item['arrival_position_error_m'])
    return errors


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


def p3_launch_command(args, seed, folder):
    """Return the launch command of one trial; the camera stays off unless a demo asks for it."""
    command = [
        'ros2', 'launch', 'hl_bringup', 'p3.launch.py',
        'navigation:=true', 'lidar:=true', f'camera:={str(args.camera).lower()}',
        f'state_estimator:={args.state_estimator}',
        f'localization:={args.localization}',
        'record:=true', f'record_profile:={args.record_profile}',
        'station_mission:=' + str(args.mission).lower(),
        f'posture:={args.posture}',
        f'payload_mass:={args.payload_mass}',
        f'seed:={seed}',
        f'record_label:=p3_nav_{args.domain_id}',
        f'record_output:={folder / "bags"}',
    ]
    if args.camera:
        # p3_flat.sdf has no light, so its camera image is flat grey; the demo world adds one.
        worlds = pathlib.Path(get_package_share_directory('hl_gazebo')) / 'worlds'
        demo_world = worlds / 'p3_demo.sdf'
        command += [f'camera_rate:={args.camera_rate}', f'world:={demo_world}']
    if args.foot_contact_radius_m is not None:
        command.append(f'foot_contact_radius:={args.foot_contact_radius_m}')
    return command


def run_trial(args, trial_index=0):
    folder = args.output
    folder.mkdir(parents=True, exist_ok=True)
    seed = args.seed + trial_index
    ground_truth_topic = ('/odom' if args.state_estimator == 'ground_truth' else
                          '/hl/p3/ground_truth/odom')
    launch_log = folder / 'gazebo_launch.log'
    monitor_log = folder / 'monitor.log'
    navigation_log = folder / 'navigation.log'
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(args.domain_id)
    env['GZ_PARTITION'] = args.gz_partition
    launch_command = p3_launch_command(args, seed, folder)
    started_wall = time.monotonic()
    start_utc = datetime.datetime.now(datetime.timezone.utc).isoformat()
    with launch_log.open('w') as stream:
        launch = subprocess.Popen(launch_command, env=env, stdout=stream,
                                  stderr=subprocess.STDOUT, start_new_session=True)
    monitor_command = [
        'ros2', 'run', 'hl_experiments', 'p3_monitor.py', '--output', str(folder),
        '--ros-args', '-p', 'use_sim_time:=true', '-p', 'ground_truth_required:=true',
        '-p', 'ground_truth_topic:=' + ground_truth_topic,
    ]
    with monitor_log.open('w') as stream:
        monitor = subprocess.Popen(monitor_command, env=env, stdout=stream,
                                   stderr=subprocess.STDOUT, start_new_session=True)
    navigation_command = [
        'ros2', 'run', 'hl_experiments', 'p3_navigation_trial.py',
        '--runs', str(args.runs),
        '--output', str(folder / 'navigation.json'),
        '--startup-timeout', str(args.startup_timeout),
        '--goal-timeout', str(args.goal_timeout),
        '--lidar-timeout', str(args.lidar_timeout),
        '--ground-truth-topic', ground_truth_topic,
        '--ros-args', '-p', 'use_sim_time:=true',
    ]
    if args.mission:
        navigation_command.append('--mission')
    for waypoint in args.waypoint:
        navigation_command.extend(['--waypoint', waypoint])
    with navigation_log.open('w') as stream:
        navigation = subprocess.Popen(navigation_command, env=env, stdout=stream,
                                      stderr=subprocess.STDOUT, start_new_session=True)

    launch_children = {}
    monitor_children = {}
    navigation_children = {}
    remember_children(launch, launch_children)
    remember_children(monitor, monitor_children)
    remember_children(navigation, navigation_children)
    deadline = started_wall + args.timeout_wall
    fall_seen = False
    while navigation.poll() is None and launch.poll() is None and time.monotonic() < deadline:
        remember_children(launch, launch_children)
        remember_children(monitor, monitor_children)
        remember_children(navigation, navigation_children)
        time.sleep(0.25)
        if monitor_log.exists() and 'P3_FALL ' in monitor_log.read_text(errors='replace'):
            fall_seen = True
            terminate_group(navigation, timeout=5.0)
            break
    timed_out = time.monotonic() >= deadline
    if navigation.poll() is None:
        terminate_group(navigation, timeout=5.0, remembered=navigation_children)
    done_wall = time.monotonic()
    terminate_group(monitor, timeout=10.0, remembered=monitor_children)
    terminate_group(launch, timeout=45.0, remembered=launch_children)
    end_wall = time.monotonic()
    navigation_result = marker(navigation_log, 'P3_NAVIGATION_DONE') or {}
    ready = marker(navigation_log, 'P3_NAVIGATION_READY') or {}
    metrics_path = folder / 'metrics.json'
    metrics = json.loads(metrics_path.read_text()) if metrics_path.exists() else {}
    bag_root = folder / 'bags'
    bag_paths = sorted(str(path) for path in bag_root.glob('*')
                       if path.is_dir() and (path / 'metadata.yaml').exists())
    active_sim = navigation_result.get('active_sim_time_s')
    active_wall = navigation_result.get('active_wall_time_s')
    result = {
        'result': (
            'fall' if fall_seen or metrics.get('fall_count', 0) else
            'timeout' if timed_out else
            navigation_result.get('result', 'infrastructure_failure')),
        'runs_requested': args.runs,
        'seed': seed,
        'mode': 'mission' if args.mission else 'direct_nav2',
        'state_estimator': args.state_estimator,
        'localization': args.localization,
        'foot_contact_radius_m': args.foot_contact_radius_m,
        'posture': args.posture,
        'payload_mass_kg': args.payload_mass,
        'wall_start_utc': start_utc,
        'startup_wall_s': ready.get('startup_wall_s'),
        'lidar_first_wall_s': navigation_result.get(
            'lidar_first_wall_s', ready.get('lidar_first_wall_s')),
        'active_sim_time_s': active_sim,
        'active_wall_s': active_wall,
        'shutdown_wall_s': round(max(0.0, end_wall - done_wall), 3),
        'total_wall_s': round(end_wall - started_wall, 3),
        'real_time_factor': active_sim / active_wall if active_sim and active_wall else None,
        'navigation': navigation_result,
        'trial_started': bool(ready),
        'metrics': metrics,
        'mcap_path': bag_paths[0] if len(bag_paths) == 1 else None,
        'mcap_candidates': bag_paths,
        'logs': {'gazebo': str(launch_log), 'monitor': str(monitor_log),
                 'navigation': str(navigation_log)},
        'ros_domain_id': args.domain_id,
        'gz_partition': args.gz_partition,
    }
    (folder / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs', type=int, default=1,
                        help='Repeat the route this many times within each fresh trial')
    parser.add_argument('--trials', type=int, default=1,
                        help='Number of independent fresh Gazebo trials')
    parser.add_argument('--mission', action='store_true',
                        help='run the no-box station BT through the mission manager')
    parser.add_argument('--state-estimator', choices=('ekf', 'ground_truth'), default='ekf',
                        help='Use the EKF, or simulator ground truth for localization diagnosis')
    parser.add_argument('--localization', choices=('amcl', 'none'), default='amcl',
                        help='map -> odom from AMCL on the LiDAR, or fixed at the start pose')
    parser.add_argument('--waypoint', action='append', default=[], metavar='X,Y,YAW',
                        help='map-frame goal in metres and radians; default is a 20 m loop')
    parser.add_argument('--output', type=pathlib.Path,
                        default=pathlib.Path('data/p3/navigation'))
    parser.add_argument('--domain-id', type=int, default=180)
    parser.add_argument('--seed', type=int, default=0,
                        help='Seed for the first fresh trial; later trials increment it')
    parser.add_argument('--foot-contact-radius-m', type=float,
                        help='Override the P3 foot contact radius for a matched dynamics trial')
    parser.add_argument('--posture', choices=('p3_walk', 'carry', 'carry_close'),
                        default='p3_walk',
                        help='arm posture: as in Gate 3, carrying as the delivery does, or with '
                             'the box close to the torso')
    parser.add_argument('--payload-mass', type=float, default=0.0, metavar='KG',
                        help='mass of a box fixed in the hands; needs a carry posture')
    parser.add_argument('--camera', action='store_true',
                        help='Record the head camera for a demo; gate campaigns run without it')
    parser.add_argument('--camera-rate', type=float, default=10.0,
                        help='Camera rate in Hz, used with --camera')
    parser.add_argument('--record-profile', default='p3',
                        help='Recording profile; scripts/demo.sh p3 uses p3_demo')
    parser.add_argument('--gz-partition', default='p3_navigation_00')
    parser.add_argument('--startup-timeout', type=float, default=120.0)
    parser.add_argument('--goal-timeout', type=float, default=180.0)
    parser.add_argument('--lidar-timeout', type=float, default=LIDAR_TIMEOUT_S,
                        help='wall seconds to wait for the first LiDAR message')
    parser.add_argument('--timeout-wall', type=float, default=3600.0,
                        help='Allow a 20-run gate campaign to complete at an RTF near 0.5')
    args = parser.parse_args(argv)
    if args.runs < 1:
        parser.error('--runs must be positive')
    if args.trials < 1:
        parser.error('--trials must be positive')
    if args.domain_id + args.trials - 1 > 232:
        parser.error('--domain-id plus --trials exceeds the supported ROS domain range')
    if args.mission and args.waypoint:
        parser.error('--mission uses the P3 station route and cannot take --waypoint')
    if args.payload_mass < 0.0 or (args.payload_mass > 0.0 and args.posture == 'p3_walk'):
        parser.error('--payload-mass must be zero, or positive with a carry posture')
    if args.foot_contact_radius_m is not None and args.foot_contact_radius_m <= 0.0:
        parser.error('--foot-contact-radius-m must be positive')
    course = tuple(parse_waypoint(item) for item in args.waypoint) if args.waypoint else (
        () if args.mission else DEFAULT_COURSE)
    route_distance, turns = course_summary(course)

    args.output.mkdir(parents=True, exist_ok=True)
    results = []
    for index in range(args.trials):
        trial_args = SimpleNamespace(**vars(args))
        trial_args.output = args.output / f'trial_{index:02d}'
        trial_args.domain_id = args.domain_id + index
        trial_args.gz_partition = f'{args.gz_partition}_{index:02d}'
        results.append(run_trial(trial_args, index))

    attempted_runs = args.trials * args.runs
    completed_runs = sum(
        result.get('navigation', {}).get('runs_completed', 0) for result in results)
    navigation_success_rate = completed_runs / attempted_runs if attempted_runs else 0.0
    fall_count = sum(result.get('metrics', {}).get('fall_count', 0) for result in results)
    trials_started = sum(bool(result.get('trial_started')) for result in results)
    tracking_evidence_trials = sum(
        result.get('metrics', {}).get('averaged_velocity_tracking_samples', 0) > 0
        for result in results)
    rtf_evidence_trials = sum(result.get('real_time_factor') is not None for result in results)
    mcap_evidence_trials = sum(bool(result.get('mcap_path')) for result in results)
    tracking_sum = tracking_samples = 0.0
    averaged_sum = averaged_samples = 0.0
    rtf_values = []
    for result in results:
        metrics = result.get('metrics', {})
        count = metrics.get('unsupported_velocity_tracking_samples', 0)
        rmse = metrics.get('unsupported_velocity_rmse_xy_m_s')
        if count and rmse is not None:
            tracking_sum += float(rmse) ** 2 * count
            tracking_samples += count
        count = metrics.get('averaged_velocity_tracking_samples', 0)
        rmse = metrics.get('averaged_velocity_rmse_xy_m_s')
        if count and rmse is not None:
            averaged_sum += float(rmse) ** 2 * count
            averaged_samples += count
        if result.get('real_time_factor') is not None:
            rtf_values.append(result['real_time_factor'])
    velocity_rmse = math.sqrt(tracking_sum / tracking_samples) if tracking_samples else None
    averaged_rmse = math.sqrt(averaged_sum / averaged_samples) if averaged_samples else None
    errors = [error for result in results
              for error in arrival_errors(result.get('navigation', {}))]
    false_arrivals = sum(result['result'] == 'false_arrival' for result in results)
    minimum_rtf = min(rtf_values) if rtf_values else None
    gate_scope = 'station_mission' if args.mission else 'course'
    gate_checks = (evaluate_station_gate(
        args.trials, trials_started, args.runs, completed_runs, fall_count,
        mcap_evidence_trials)
                   if args.mission else evaluate_course_gate(
                       route_distance, turns, args.trials, trials_started, args.runs,
                       completed_runs, fall_count, averaged_rmse,
                       tracking_evidence_trials, minimum_rtf, rtf_evidence_trials,
                       mcap_evidence_trials))
    summary = {
        'mode': 'mission' if args.mission else 'direct_nav2',
        'trials_requested': args.trials,
        'runs_per_trial_requested': args.runs,
        'course_distance_m': route_distance if not args.mission else None,
        'course_turns': turns if not args.mission else None,
        'runs_attempted': attempted_runs,
        'runs_completed': completed_runs,
        'trials_started': trials_started,
        'velocity_evidence_trials': tracking_evidence_trials,
        'rtf_evidence_trials': rtf_evidence_trials,
        'mcap_evidence_trials': mcap_evidence_trials,
        'navigation_success_rate': navigation_success_rate,
        'localization': args.localization,
        'false_arrivals': false_arrivals,
        'arrival_checks': len(errors),
        'arrival_position_error_mean_m': sum(errors) / len(errors) if errors else None,
        'arrival_position_error_max_m': max(errors) if errors else None,
        'fall_count': fall_count,
        'averaged_velocity_rmse_xy_m_s': averaged_rmse,
        'averaged_velocity_tracking_samples': averaged_samples,
        'averaged_velocity_window_s': AVERAGING_WINDOW_S,
        'unsupported_velocity_rmse_xy_m_s': velocity_rmse,
        'unsupported_velocity_tracking_samples': tracking_samples,
        'minimum_real_time_factor': minimum_rtf,
        'lidar_timeout_s': args.lidar_timeout,
        'lidar_first_wall_s': spread(result.get('lidar_first_wall_s') for result in results),
        'startup_wall_s': spread(result.get('startup_wall_s') for result in results),
        'gate_scope': gate_scope,
        'gate_checks': gate_checks,
        'gate_pass': all(gate_checks.values()),
        'wall_total_s': sum(result.get('total_wall_s', 0.0) for result in results),
        'trials': results,
    }
    summary_path = args.output / 'campaign.json'
    summary_path.write_text(json.dumps(summary, indent=2) + '\n')
    print(summary_path)
    return 1 if any(result['result'] in ('timeout', 'infrastructure_failure')
                    for result in results) else 0


if __name__ == '__main__':
    raise SystemExit(main())
