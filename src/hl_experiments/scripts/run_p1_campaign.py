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

"""Run seeded, headless missions and preserve isolated timing and MCAP artifacts."""

import argparse
import csv
import datetime
import hashlib
import json
import math
import os
import pathlib
import re
import signal
import subprocess
import tempfile
import time

from hl_gazebo import faults
from p1_report import summarize, write_report
import yaml

# The P1 mission picks and places on the spot; the P2 mission carries the box to the truck.
MISSIONS = {
    'stationary': {'launch': 'p1.launch.py', 'profile': 'p1', 'locomotion_mode': 'pinned',
                   'topics': ()},
    'delivery': {'launch': 'p2.launch.py', 'profile': 'p2', 'locomotion_mode': 'planar',
                 'topics': ('/odom', '/cmd_vel', '/cmd_vel_nav', '/hl/cmd_vel_skill',
                            '/hl/manipulation/arms', '/base_state_broadcaster/joint_states')},
}
# No detection and no approach: a mission can fail before them.
LATER_TOPICS = {'/hl/objects', '/hl/perception/pose_error', '/hl/cmd_vel_skill'}


def parse_seeds(value):
    if '-' in value:
        first, last = (int(part) for part in value.split('-', 1))
        if last < first:
            raise argparse.ArgumentTypeError('seed range end must be >= start')
        return list(range(first, last + 1))
    try:
        return [int(part) for part in value.split(',') if part]
    except ValueError as error:
        raise argparse.ArgumentTypeError(str(error)) from error


def run_command(command, env, timeout=10.0):
    return subprocess.run(command, env=env, capture_output=True, text=True, timeout=timeout)


def wait_for_action(env, launch, timeout, action_name):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if launch.poll() is not None:
            return False, f'launch exited with status {launch.returncode}'
        try:
            result = run_command(['ros2', 'action', 'list'], env, timeout=5.0)
            if action_name in result.stdout.splitlines():
                return True, ''
        except (subprocess.TimeoutExpired, OSError):
            pass
        time.sleep(1.0)
    return False, f'action server unavailable after {timeout:.0f} seconds'


def send_goal(command, env, timeout, answer_timeout=20.0, attempts=3):
    """
    Run `ros2 action send_goal` and return its result and how often the goal was sent.

    The answer of the server gets lost when the new client is not fully connected yet. The server
    then drops the goal, so it is safe to send it again.
    """
    end = time.monotonic() + timeout
    env = {**env, 'PYTHONUNBUFFERED': '1'}
    for attempt in range(1, attempts + 1):
        answer_by = time.monotonic() + answer_timeout
        with tempfile.TemporaryFile() as output:
            process = subprocess.Popen(command, env=env, stdout=output,
                                       stderr=subprocess.STDOUT, text=True)

            def text():
                # Not seek and read: the process writes at the same file position.
                size = os.fstat(output.fileno()).st_size
                return os.pread(output.fileno(), size, 0).decode(errors='replace')

            answered = False
            try:
                while process.poll() is None:
                    answered = answered or 'Goal accepted' in text()
                    if time.monotonic() > end:
                        raise subprocess.TimeoutExpired(command, timeout, output=text())
                    if not answered and attempt < attempts and time.monotonic() > answer_by:
                        break
                    time.sleep(0.2)
                else:
                    return (subprocess.CompletedProcess(
                        command, process.returncode, stdout=text(), stderr=''), attempt)
            finally:
                if process.poll() is None:
                    process.kill()
                    process.wait()


def stop_process(process):
    """Stop the launch and return True if it ignored the first request."""
    if process.poll() is not None:
        return False
    try:
        process.send_signal(signal.SIGINT)
        process.wait(timeout=45.0)
        return False
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            process.send_signal(signal.SIGTERM)
            process.wait(timeout=10.0)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                process.kill()
            except ProcessLookupError:
                pass
            process.wait(timeout=5.0)
    return True


def stop_ros_daemon(env):
    """Stop the ROS CLI daemon for this isolated domain before the next trial starts."""
    try:
        subprocess.run(['ros2', 'daemon', 'stop'], env=env, capture_output=True,
                       text=True, timeout=5.0, check=False)
    except (OSError, subprocess.TimeoutExpired):
        pass


def _read_kpi(kpi_dir):
    path = kpi_dir / 'trials.csv'
    if not path.exists():
        return {}
    with path.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    return rows[0] if len(rows) == 1 else {}


def _check_bag(bag, label, seed, args, finished=True):
    """Reject stale, empty or unfinished recordings, even if a file exists."""
    meta = yaml.safe_load((bag.parent / 'metadata.yaml').read_text())
    info = meta['rosbag2_bagfile_information']
    mission = MISSIONS[args.mission]
    tags = info['custom_data']
    if (info['storage_identifier'] != 'mcap' or info['relative_file_paths'] != [bag.name]
            or tags['label'] != label or int(tags['seed']) != seed
            or tags['profile'] != mission['profile']
            or tags['locomotion_mode'] != mission['locomotion_mode']):
        raise ValueError('recording identity mismatch')
    with bag.open('rb') as stream:
        stream.seek(-8, os.SEEK_END)
        if stream.read() != b'\x89MCAP0\r\n':
            raise ValueError('incomplete MCAP footer')
    topics = {t['topic_metadata']['name'] for t in info['topics_with_message_count']
              if t['message_count'] > 0}
    required = {'/joint_states', '/hl/sim/ground_truth/poses', '/hl/sim/scenario',
                '/hl/safety/estop', *mission['topics']}
    if not args.grasp_only:
        required.update(('/hl/events', '/hl/mission/status'))
        if args.object_source == 'fiducial':
            required.update(('/hl/objects', '/hl/perception/pose_error'))
    if not finished:
        required -= LATER_TOPICS
    if required - topics:
        raise ValueError(f'missing messages on {sorted(required - topics)}')


def _validate_snapshot(args, manifest):
    settings = manifest['settings']
    if not set(args.seeds) <= set(parse_seeds(settings['seeds'])):
        raise ValueError('seed outside frozen campaign')
    expected = {key: getattr(args, key) for key in (
        'grasp_mode', 'object_source', 'camera', 'lidar', 'groot2', 'ik_seed',
        'ik_seed_pick_lift', 'ik_seed_place_carry', 'grasp_only')}
    expected.update(record_mcap=args.record, action_feedback=args.feedback,
                    headless=True, startup_timeout_s=args.startup_timeout,
                    mission_timeout_s=args.mission_timeout, shutdown_grace_s=args.shutdown_grace)
    if settings.get('cpu_quota') is not None:
        expected['cpu_quota'] = float(os.environ['P1_CPU_QUOTA'])
    expected['mission'] = args.mission
    defaults = {'grasp_only': False, 'mission': 'stationary'}  # absent from older manifests
    for key, value in expected.items():
        if settings.get(key, defaults.get(key)) != value:
            raise ValueError(f'{key} differs from the frozen settings')
    image = os.environ.get('P1_IMAGE_ID')
    if image and image != manifest['container']['image_id']:
        raise ValueError('container differs from the frozen image')
    for row in [manifest['scenario'], *manifest['source_files']]:
        path = pathlib.Path(row['path'])
        if hashlib.sha256(path.read_bytes()).hexdigest() != row['sha256']:
            raise ValueError(f'{path} differs from the frozen snapshot')


def _parse_logged_timings(log_path):
    timings = {}
    pattern = re.compile(r'P1_TIMING stage=([a-z_]+) elapsed_s=([0-9.]+)')
    try:
        contents = log_path.read_text(errors='replace')
    except OSError:
        return timings
    for stage, elapsed in pattern.findall(contents):
        entry = timings.setdefault(stage, {'elapsed_s': 0.0, 'count': 0})
        entry['elapsed_s'] += float(elapsed)
        entry['count'] += 1
    for entry in timings.values():
        entry['elapsed_s'] = round(entry['elapsed_s'], 3)
    return timings


def _parse_steps(text):
    """Return {step: seconds} from the steps_sim_s column of a KPI row."""
    return {step: float(duration) for step, duration in (
        item.split('=') for item in (text or '').split(';') if item)}


def _parse_parking(log_text):
    """Return the parking errors of the approaches to the box and to the slot, in this order."""
    keys = ('distance_m', 'side_m', 'heading_deg')
    return [dict(zip(keys, map(float, values))) for values in re.findall(
        r'HL_PARKED distance_m=([\d.e+-]+) side_m=([\d.e+-]+) heading_deg=([\d.e+-]+)', log_text)]


def _fault(launch_args):
    """Return the fault that the launch arguments inject, or nothing."""
    names = [value.partition(':=')[2] for value in launch_args if value.startswith('fault:=')]
    return names[-1] if names else ''


def _ended_as_expected(fault, outcome, log_text):
    """Return whether the fault happened and the mission then ended as hl_gazebo.faults says."""
    expected, stops = faults.FAULTS[fault].expected, faults.FAULTS[fault].stops
    return ('FAULT_INJECTED' in log_text and (not stops or 'E-stop engaged' in log_text) and
            outcome['mission_success'] == (expected == faults.SUCCEEDED) and
            outcome.get('failure_code', '') == expected)


def _failure_stage(reason, action_text='', startup=False):
    if startup:
        return 'startup'
    primary = reason.lower()
    text = f'{primary}\n{action_text}'.lower()
    # The steps of Nav2 and of the locomotion skills name themselves in front of the reason.
    if re.search(r'\bwalk_\w+ failed', primary) or 'navigate_to_pose' in primary:
        return 'navigation'
    if re.search(r'\b(approach|leave)_\w+ failed', primary):
        return 'locomotion'
    if 'ik ' in primary or 'clearance' in primary or 'joint limit' in primary:
        return 'ik_clearance'
    # -4 is CONTROL_FAILED and -6 is TIMED_OUT: both end a move that had a valid plan.
    if (any(marker in primary for marker in ('settle', 'execution')) or
            re.search(r'error code -[46]\b', primary)):
        return 'execution'
    if any(marker in primary for marker in ('moveit', 'move_group', 'planning')):
        return 'planning'
    if 'detect' in primary or 'perception' in primary:
        return 'detection'
    if any(marker in primary for marker in ('already released', 'placed', 'place',
                                            'detach', 'release')):
        return 'place_release'
    if any(marker in primary for marker in ('holding', 'grasp', 'attached')):
        return 'grasp_verification'
    if any(marker in primary for marker in ('timed out', 'timeout')):
        return 'timeout'
    if 'ik ' in text or 'clearance' in text or 'joint limit' in text:
        return 'ik_clearance'
    if 'moveit' in text or 'move_group' in text or 'planning' in text:
        return 'moveit_planning_execution'
    if 'holding' in text or 'grasp' in text or 'attached' in text:
        return 'grasp_verification'
    if 'placed' in text or 'place' in text or 'detach' in text or 'release' in text:
        return 'place_release'
    if 'timed out' in text or 'timeout' in text:
        return 'timeout'
    return 'mission_or_infrastructure'


def _process_faults(log_text):
    """
    Return (forced_shutdown, unexpected_deaths) from a launch log.

    Gazebo sometimes ignores SIGINT after a finished mission, and ros2 launch then kills it. This
    cannot change the recorded mission, so it counts as a forced shutdown. Every other death is a
    fault, including a Gazebo crash that no shutdown request preceded.
    """
    escalated = {name: match.start() for match in re.finditer(
        r"process\[([\w.-]+)\] failed to terminate .* escalating to 'SIGTERM'", log_text)
        for name in [match.group(1)]}
    deaths = [match.group(1) for match in re.finditer(
        r'\[([\w.-]+)\]: process has died', log_text)
        if not (match.group(1).startswith('gz-') and
                match.start() > escalated.get(match.group(1), len(log_text)))]
    return bool(escalated), deaths


def one_trial(seed, args, index):
    started = time.monotonic()
    container_startup = 0.0
    queue_time = 0.0
    if index == 0 and os.environ.get('P1_JOB_START_EPOCH'):
        try:
            container_startup = max(0.0, time.time() - float(os.environ['P1_JOB_START_EPOCH']))
        except ValueError:
            container_startup = 0.0
    if index == 0:
        try:
            queue_time = max(0.0, float(os.environ.get('P1_QUEUE_TIME_S', '0')))
        except ValueError:
            queue_time = 0.0
    try:
        cpu_quota = float(os.environ['P1_CPU_QUOTA'])
    except (KeyError, ValueError):
        cpu_quota = None
    stamp = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds')
    domain = (args.domain + index) % 232
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(domain)
    partition = f'hl_p1_{args.run_id}_{seed}_{domain}'
    env['GZ_PARTITION'] = partition
    env['HL_P1_SNAPSHOT_ID'] = args.snapshot_id
    trial_dir = args.output / 'seeds' / f'{seed}' / args.run_id
    log_path = trial_dir / 'launch.log'
    action_path = trial_dir / 'action_output.txt'
    kpi_dir = trial_dir / 'kpi'
    bag_dir = trial_dir / 'bags'
    capture_dir = trial_dir / 'moveit_cases'
    for directory in (trial_dir, kpi_dir, bag_dir, capture_dir):
        directory.mkdir(parents=True, exist_ok=False)
    mission = MISSIONS[args.mission]
    label = f"{mission['profile']}_{args.run_id}_seed_{seed}"
    launch_command = [
        'ros2', 'launch', 'hl_bringup', mission['launch'], f'seed:={seed}',
        'headless:=true', 'foxglove:=false',
        f'ik_seed:={args.ik_seed}',
        f'ik_seed_pick_lift:={args.ik_seed_pick_lift}',
        f'ik_seed_place_carry:={args.ik_seed_place_carry}',
        f'camera:={str(args.camera).lower()}', f'lidar:={str(args.lidar).lower()}',
        f'grasp_mode:={args.grasp_mode}', f'object_source:={args.object_source}',
        f'grasp_assist:={str(args.grasp_mode == "assisted").lower()}',
        f'groot2:={str(args.groot2).lower()}',
        f'record:={str(args.record).lower()}', f"record_profile:={mission['profile']}",
        f'record_label:={label}', f'record_output:={bag_dir}', f'kpi_output:={kpi_dir}',
        *args.launch_arg,
    ]
    env['HL_MOVEIT_CAPTURE_DIR'] = str(capture_dir)
    outcome = {
        'utc': stamp, 'seed': seed, 'domain': domain, 'gz_partition': partition,
        'grasp_mode': args.grasp_mode, 'object_source': args.object_source,
        'camera': args.camera, 'lidar': args.lidar, 'groot2': args.groot2,
        'launch_args': list(args.launch_arg), 'mission': args.mission,
        'grasp_only': args.grasp_only, 'workers': args.workers,
        'ik_seed': args.ik_seed,
        'ik_seed_pick_lift': args.ik_seed_pick_lift,
        'ik_seed_place_carry': args.ik_seed_place_carry,
        'cpu_quota': cpu_quota,
        'success': False, 'mission_success': False,
        'forced_shutdown': False,
        'fault': _fault(args.launch_arg), 'as_expected': None,
        'failure_reason': '', 'failure_stage': '', 'log': str(log_path),
        'action_output_file': str(action_path), 'bag': '', 'kpi': str(kpi_dir / 'trials.csv'),
        'moveit_cases': str(capture_dir),
        'snapshot_id': args.snapshot_id,
        'snapshot_manifest': str(args.snapshot_manifest or ''),
        'timings': {'container_startup_s': round(container_startup, 3),
                    'queue_time_s': round(queue_time, 3)},
    }
    launch = None
    startup_done = None
    action_started = None
    shutdown_started = None
    action_text = ''
    try:
        with log_path.open('w') as log:
            launch = subprocess.Popen(launch_command, env=env, stdout=log,
                                      stderr=subprocess.STDOUT, start_new_session=True, text=True)
            expected_action = ('/hl/manipulation/pick' if args.grasp_only
                               else '/hl/mission/execute')
            ready, reason = wait_for_action(env, launch, args.startup_timeout, expected_action)
            startup_done = time.monotonic()
            outcome['timings']['startup_s'] = round(startup_done - started, 3)
            if not ready:
                outcome['failure_reason'] = reason
                outcome['failure_stage'] = _failure_stage(reason, startup=True)
            else:
                if args.grasp_only:
                    command = ['ros2', 'action', 'send_goal', '/hl/manipulation/pick',
                               'hl_msgs/action/Pick',
                               f"{{grasp_mode: '{args.grasp_mode}'}}"]
                else:
                    goal = (f"{{mission_id: '{label}', grasp_mode: '{args.grasp_mode}', "
                            f"object_source: '{args.object_source}'}}")
                    command = ['ros2', 'action', 'send_goal', '/hl/mission/execute',
                               'hl_msgs/action/ExecuteMission', goal]
                if args.feedback:
                    command.append('--feedback')
                action_started = time.monotonic()
                try:
                    result, outcome['goal_sends'] = send_goal(
                        command, env, args.mission_timeout)
                    action_text = result.stdout + '\n' + result.stderr
                    action_path.write_text(action_text)
                    success = bool(re.search(r'\bsuccess:\s*true\b', action_text,
                                             re.IGNORECASE))
                    status = re.search(r'Goal finished with status:\s*(\w+)', action_text)
                    outcome['action_status'] = status.group(1) if status else ''
                    outcome['mission_success'] = (
                        success and result.returncode == 0 and
                        outcome['action_status'] == 'SUCCEEDED')
                    if not outcome['mission_success']:
                        reason_match = re.search(r'failure_reason:\s*(.+)', action_text)
                        outcome['failure_reason'] = (reason_match.group(1).strip()
                                                     if reason_match
                                                     else 'mission action failed')
                except subprocess.TimeoutExpired as error:
                    action_text = str(error.stdout or '') + '\n' + str(error.stderr or '')
                    action_path.write_text(action_text)
                    outcome['failure_reason'] = 'mission action timed out'
                outcome['timings']['mission_action_s'] = round(
                    time.monotonic() - action_started, 3)
                if not outcome['mission_success']:
                    outcome['failure_stage'] = _failure_stage(
                        outcome['failure_reason'], action_text)
    except Exception as error:  # noqa: BLE001
        outcome['failure_reason'] = f'runner error: {type(error).__name__}: {error}'
        outcome['failure_stage'] = 'runner_infrastructure'
    finally:
        shutdown_started = time.monotonic()
        if launch is not None:
            if startup_done is not None and args.shutdown_grace > 0.0:
                time.sleep(args.shutdown_grace)
            outcome['forced_shutdown'] = stop_process(launch)
        stop_ros_daemon(env)
        outcome['timings']['shutdown_s'] = round(time.monotonic() - shutdown_started, 3)

    outcome['timings']['wall_s'] = round(time.monotonic() - started + container_startup, 3)
    outcome['timings']['elapsed_from_submit_s'] = round(
        outcome['timings']['wall_s'] + queue_time, 3)
    if startup_done is not None and action_started is not None:
        outcome['timings']['mission_start_s'] = round(action_started - started, 3)
    kpi = _read_kpi(kpi_dir)
    if (kpi.get('mission_id') != label or kpi.get('seed') != str(seed)
            or kpi.get('grasp_mode') != args.grasp_mode
            or kpi.get('object_source') != args.object_source
            or kpi.get('locomotion_mode') != mission['locomotion_mode']):
        kpi = {}
    outcome['state'] = kpi.get('state', '')
    outcome['kpi_complete'] = bool(kpi)
    outcome['detection_measured'] = bool(
        kpi and kpi.get('detect_s') not in ('', None))
    if kpi:
        for field, stage in (('detect_s', 'detection_s'), ('pick_s', 'pick_s'),
                             ('place_s', 'place_s'), ('cycle_time_s', 'mission_cycle_s'),
                             ('cycle_sim_s', 'mission_sim_s')):
            try:
                outcome['timings'][stage] = float(kpi[field])
            except (KeyError, TypeError, ValueError):
                pass
        outcome['steps_sim_s'] = _parse_steps(kpi.get('steps_sim_s'))
        outcome['failure_code'] = kpi.get('failure_code', '')
        outcome['recoveries'] = int(kpi.get('recoveries') or 0)
        timings = outcome['timings']
        if timings.get('mission_cycle_s') and 'mission_sim_s' in timings:
            outcome['real_time_factor'] = round(
                timings['mission_sim_s'] / timings['mission_cycle_s'], 3)
    logged = _parse_logged_timings(log_path)
    for stage, value in logged.items():
        key = {'ik': 'ik_s', 'planning': 'planning_s',
               'execution': 'execution_s'}.get(stage, f'{stage}_s')
        outcome['timings'][key] = value['elapsed_s']
        outcome['timings'][f'{stage}_requests'] = value['count']

    # A mission that failed at an early step never sent the messages of the later ones.
    finished = not outcome.get('failure_code')
    bags = sorted(bag_dir.rglob('*.mcap')) if bag_dir.exists() else []
    if len(bags) == 1:
        outcome['bag'] = str(bags[0])
    artifact_errors = []
    if args.record and len(bags) == 0:
        artifact_errors.append('no MCAP was recorded')
    elif args.record and len(bags) > 1:
        artifact_errors.append(f'expected one MCAP but found {len(bags)}')
    elif args.record:
        try:
            _check_bag(bags[0], label, seed, args, finished)
        except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as error:
            artifact_errors.append(f'invalid MCAP: {error}')
    log_text = log_path.read_text(errors='replace') if log_path.is_file() else ''
    if args.mission == 'delivery':
        outcome['parking'] = _parse_parking(log_text)
    if outcome['fault']:
        outcome['as_expected'] = _ended_as_expected(outcome['fault'], outcome, log_text)
    forced, deaths = _process_faults(log_text)
    outcome['forced_shutdown'] |= forced
    if deaths or re.search(r'Traceback \(most recent call last\)|terminate called',
                           log_text + action_text):
        artifact_errors.append(' '.join(['node exception or process death', *deaths]))
    terminal = {'SUCCEEDED': 'SUCCEEDED', 'ABORTED': 'FAILED', 'CANCELED': 'CANCELED'}
    if outcome.get('action_status') not in terminal:
        artifact_errors.append('no terminal action result')
    if not args.grasp_only:
        if not kpi or kpi['state'] != terminal.get(outcome.get('action_status')):
            artifact_errors.append('missing or inconsistent terminal KPI')
        elif kpi['success'].lower() != str(outcome['mission_success']).lower():
            artifact_errors.append('KPI result does not match the mission action')
        outcome['sensors'] = {key: kpi.get(key + '_seen') == 'True'
                              for key in ('rgb', 'depth', 'lidar')}
        for key, enabled in [('rgb', args.camera), ('depth', args.camera), ('lidar', args.lidar)]:
            if enabled and not outcome['sensors'][key]:
                artifact_errors.append(f'no {key} data')
        outcome['estop_engaged'] = kpi.get('estop_engaged') == 'True'
        # A mission that succeeds without such a fault must not have met an E-stop.
        stops = bool(outcome['fault']) and faults.FAULTS[outcome['fault']].stops
        if kpi.get('estop_seen') != 'True' or (outcome['mission_success'] and
                                               outcome['estop_engaged'] != stops):
            artifact_errors.append('missing or inconsistent safety state')
        if args.object_source == 'fiducial':
            for key in ('pose_error_median_m', 'pose_yaw_error_median_deg'):
                try:
                    value = float(kpi[key])
                    if not math.isfinite(value) or value < 0:
                        raise ValueError
                    outcome[key] = value
                except (KeyError, TypeError, ValueError):
                    if finished:
                        artifact_errors.append(f'invalid {key}')
            if finished and not outcome['detection_measured']:
                artifact_errors.append('missing detection latency')
        if outcome['mission_success']:
            placed = re.findall(r'P1_PLACED error_m=([\d.e+-]+) yaw_deg=([\d.e+-]+) '
                                r'tilt_deg=([\d.e+-]+)', log_text)
            if placed:
                outcome['placement'] = dict(zip(('error_m', 'yaw_deg', 'tilt_deg'),
                                                map(float, placed[-1])))
            else:
                artifact_errors.append('no settled placement')
    outcome['artifact_errors'] = artifact_errors
    outcome['evidence_complete'] = args.record and not artifact_errors
    if artifact_errors:
        outcome['success'] = False
        outcome['failure_reason'] = '; '.join(
            part for part in (outcome['failure_reason'], *artifact_errors) if part)
        if not outcome['failure_stage']:
            outcome['failure_stage'] = (
                'recording_infrastructure' if args.record and not bags
                else 'measurement_infrastructure')
    else:
        outcome['success'] = outcome['mission_success']
    (trial_dir / 'trial.json').write_text(json.dumps(outcome, indent=2) + '\n')
    return outcome


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seeds', type=parse_seeds, default=parse_seeds('0-49'))
    parser.add_argument('--mission', choices=list(MISSIONS), default='stationary',
                        help='stationary: pick and place on the spot (P1); delivery: carry the '
                        'box to the truck on the planar base (P2)')
    parser.add_argument('--grasp-mode', choices=['assisted', 'physics'], default='assisted')
    parser.add_argument('--object-source', choices=['sim_ground_truth', 'fiducial'],
                        default='fiducial')
    parser.add_argument('--grasp-only', action='store_true',
                        help='send only a Pick goal; requires ground truth and no sensors')
    parser.add_argument('--camera', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--lidar', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--groot2', action=argparse.BooleanOptionalAction, default=False,
                        help='enable the fixed-port Groot2 publisher')
    parser.add_argument('--workers', type=int, default=1,
                        help='campaign concurrency limit for result metadata')
    parser.add_argument('--ik-seed', type=int, default=42,
                        help='deterministic collision-aware IK search seed')
    parser.add_argument('--ik-seed-pick-lift', type=int, default=-1,
                        help='pick-lift seed override; -1 uses --ik-seed')
    parser.add_argument('--ik-seed-place-carry', type=int, default=-1,
                        help='place-carry seed override; -1 uses --ik-seed')
    parser.add_argument('--output', type=pathlib.Path,
                        default=pathlib.Path('build/p1_campaign'))
    parser.add_argument('--snapshot-manifest', type=pathlib.Path, default=None)
    parser.add_argument('--domain', type=int, default=60)
    parser.add_argument('--startup-timeout', type=float, default=180.0)
    parser.add_argument('--mission-timeout', type=float, default=300.0)
    parser.add_argument('--shutdown-grace', type=float, default=2.0,
                        help='let ROS action callbacks settle before stopping the launch [s]')
    parser.add_argument('--record', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--feedback', action=argparse.BooleanOptionalAction, default=False,
                        help='include per-update action feedback in action_output.txt')
    parser.add_argument('--launch-arg', action='append', default=[], metavar='NAME:=VALUE',
                        help='extra launch argument, e.g. arm_gains:=default')
    parser.add_argument('--run-id', default=datetime.datetime.now(
        datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ'))
    args = parser.parse_args(argv)
    if not args.seeds or len(set(args.seeds)) != len(args.seeds) or min(args.seeds) < 0:
        parser.error('specify unique nonnegative seeds')
    if any(':=' not in value for value in args.launch_arg):
        parser.error('--launch-arg takes NAME:=VALUE')
    if not re.fullmatch(r'[A-Za-z0-9_-]+', args.run_id):
        parser.error('invalid run ID')
    if args.workers < 1:
        parser.error('--workers must be at least one')
    if (args.ik_seed < 0 or args.ik_seed_pick_lift < -1 or
            args.ik_seed_place_carry < -1):
        parser.error('IK seeds must be nonnegative; use -1 for no stage override')
    args.snapshot_id = ''
    if args.snapshot_manifest:
        manifest = json.loads(args.snapshot_manifest.read_text())
        _validate_snapshot(args, manifest)
        args.snapshot_id = manifest['snapshot_id']
    if args.grasp_only and args.object_source != 'sim_ground_truth':
        parser.error('--grasp-only requires --object-source sim_ground_truth')
    if args.grasp_only and args.mission != 'stationary':
        parser.error('--grasp-only requires --mission stationary')
    if args.grasp_only and (args.camera or args.lidar):
        parser.error('--grasp-only requires --no-camera and --no-lidar')
    args.output.mkdir(parents=True, exist_ok=True)
    campaign_started = time.monotonic()
    results = []
    for index, seed in enumerate(args.seeds):
        print(f'[{index + 1}/{len(args.seeds)}] seed={seed} grasp={args.grasp_mode} '
              f'source={args.object_source} sensors={args.camera}/{args.lidar}', flush=True)
        result = one_trial(seed, args, index)
        results.append(result)
        print(f"seed={seed}: {'success' if result['success'] else result['failure_reason']} "
              f"wall={result.get('timings', {}).get('wall_s', 'n/a')} s", flush=True)
        report = {
            'generated_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
            'mission': args.mission,
            'grasp_mode': args.grasp_mode, 'object_source': args.object_source,
            'camera': args.camera, 'lidar': args.lidar, 'grasp_only': args.grasp_only,
            'workers': args.workers,
            'ik_seed': args.ik_seed,
            'ik_seed_pick_lift': args.ik_seed_pick_lift,
            'ik_seed_place_carry': args.ik_seed_place_carry,
            'cpu_quota': (results[0].get('cpu_quota') if results else None),
            'kpi_complete_count': sum(bool(row.get('kpi_complete')) for row in results),
            'detection_measured_count': sum(
                bool(row.get('detection_measured')) for row in results),
            'complete_evidence_count': sum(row['evidence_complete'] for row in results),
            'campaign_elapsed_s': round(time.monotonic() - campaign_started
                                        + results[0]['timings']['container_startup_s'], 3),
            'snapshot_id': args.snapshot_id,
            'snapshot_manifest': str(args.snapshot_manifest or ''),
            'trials': results,
        }
        report.update(summarize(results, args.seeds[:index + 1], report['campaign_elapsed_s'],
                                args.snapshot_id))
        write_report(args.output, report)
        (args.output / 'campaign.json').write_text(json.dumps(report, indent=2) + '\n')
        fields = ['utc', 'seed', 'domain', 'workers', 'ik_seed',
                  'ik_seed_pick_lift', 'ik_seed_place_carry', 'cpu_quota',
                  'grasp_mode', 'object_source', 'camera', 'lidar', 'groot2',
                  'grasp_only', 'kpi_complete', 'detection_measured', 'snapshot_id',
                  'success', 'mission_success', 'fault', 'as_expected', 'failure_stage',
                  'failure_code',
                  'failure_reason', 'recoveries', 'wall_s',
                  'mission_cycle_s', 'mission_sim_s', 'real_time_factor', 'forced_shutdown',
                  'startup_s', 'detection_s', 'ik_s', 'planning_s', 'execution_s',
                  'shutdown_s', 'container_startup_s', 'queue_time_s',
                  'elapsed_from_submit_s', 'bag', 'moveit_cases', 'log']
        with (args.output / 'trials.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            for trial in results:
                row = {key: trial.get(key, '') for key in fields}
                timings = trial.get('timings', {})
                for stage in ('wall_s', 'mission_cycle_s', 'mission_sim_s',
                              'startup_s', 'detection_s', 'ik_s',
                              'planning_s', 'execution_s', 'shutdown_s',
                              'container_startup_s', 'queue_time_s',
                              'elapsed_from_submit_s'):
                    if stage in timings:
                        row[stage] = timings[stage]
                writer.writerow(row)
    successes = sum(1 for row in results if row['success'])
    print(f'campaign: {successes}/{len(results)} succeeded', flush=True)
    return 0 if successes == len(results) else 1


if __name__ == '__main__':
    raise SystemExit(main())
