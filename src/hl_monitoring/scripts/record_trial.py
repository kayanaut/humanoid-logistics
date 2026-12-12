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
Record a trial to MCAP with provenance (architecture §10).

    ros2 run hl_monitoring record_trial.py [--profile p0] [--label NAME] [--duration S]
        [--output DIR] [--locomotion-mode pinned] [--seed N]

Records the topics of a profile (config/record_<profile>.yaml) with 'ros2 bag record' into
<output>/<UTC time>_<label>/. The bag's custom_data (ros2 bag info, MCAP metadata) carries the
git SHA of the workspace ('uncommitted' while the repository has no commit), whether the working
tree is dirty, the locomotion mode, the seed and the profile. Stops after --duration seconds
(wall clock) or on Ctrl-C.
"""

import argparse
import datetime
import os
import pathlib
import signal
import subprocess
import sys
import time

import yaml


def share_dir():
    try:
        from ament_index_python.packages import get_package_share_directory
        return pathlib.Path(get_package_share_directory('hl_monitoring'))
    except Exception:  # running from the source tree
        return pathlib.Path(__file__).resolve().parent.parent


def git_provenance(repo):
    """Return (sha, dirty) of the repository; sha is 'uncommitted' if there is no commit."""
    def git(*args):
        return subprocess.run(['git', '-C', str(repo), *args], capture_output=True, text=True,
                              timeout=10)
    try:
        head = git('rev-parse', '--verify', 'HEAD')
        sha = head.stdout.strip() if head.returncode == 0 else 'uncommitted'
        status = git('status', '--porcelain')
        dirty = status.returncode != 0 or bool(status.stdout.strip())
    except (OSError, subprocess.TimeoutExpired):
        return 'unknown', True
    return sha, dirty


def load_profile(name_or_path):
    path = pathlib.Path(name_or_path)
    if not path.suffix:
        path = share_dir() / 'config' / f'record_{name_or_path}.yaml'
    profile = yaml.safe_load(path.read_text())
    profile['name'] = path.stem.replace('record_', '', 1)
    return profile


def build_command(profile, output, custom_data):
    """Return the 'ros2 bag record' command line for a profile."""
    command = ['ros2', 'bag', 'record', '--output', str(output),
               '--storage', profile.get('storage', 'mcap')]
    preset = profile.get('storage_preset_profile')
    if preset:
        command += ['--storage-preset-profile', preset]
    if profile.get('use_sim_time', False):
        command.append('--use-sim-time')
    if profile.get('qos_overrides'):
        command.extend(['--qos-profile-overrides-path',
                        str(share_dir() / 'config' / profile['qos_overrides'])])
    command += ['--include-unpublished-topics', '--disable-keyboard-controls']
    command += ['--custom-data', *[f'{k}={v}' for k, v in custom_data.items()]]
    command += ['--topics', *profile['topics']]
    return command


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('--profile', default='p0', help='profile name or YAML file')
    parser.add_argument('--label', default='trial')
    parser.add_argument('--duration', type=float, default=0.0, help='seconds; 0 = until Ctrl-C')
    workspace = pathlib.Path(os.environ.get('HL_WS', os.getcwd()))
    parser.add_argument('--output', type=pathlib.Path, default=workspace / 'data' / 'bags')
    parser.add_argument('--repo', type=pathlib.Path, default=workspace)
    parser.add_argument('--locomotion-mode', default='pinned')
    parser.add_argument('--seed', default='none')
    args = parser.parse_args(argv)

    profile = load_profile(args.profile)
    sha, dirty = git_provenance(args.repo)
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    output = args.output / f'{stamp}_{args.label}'
    output.parent.mkdir(parents=True, exist_ok=True)
    custom_data = {
        'git_sha': sha, 'git_dirty': str(dirty).lower(), 'locomotion_mode': args.locomotion_mode,
        'seed': args.seed, 'profile': profile['name'], 'label': args.label,
    }
    command = build_command(profile, output, custom_data)
    print('recording to', output, flush=True)
    # Keep rosbag out of launch's process group. The launch manager forwards SIGINT to its own
    # children; an inherited group lets rosbag receive the signal both directly and from this
    # wrapper, interrupting its MCAP finalization.
    process = subprocess.Popen(command, start_new_session=True)
    try:
        if args.duration > 0:
            try:
                process.wait(timeout=args.duration)
            except subprocess.TimeoutExpired:
                pass
        else:
            process.wait()
    except KeyboardInterrupt:
        pass
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=30)
            except subprocess.TimeoutExpired:
                process.kill()
                time.sleep(1)
    print(output, flush=True)
    return 0 if process.returncode in (0, -signal.SIGINT) else process.returncode


if __name__ == '__main__':
    sys.exit(main())
