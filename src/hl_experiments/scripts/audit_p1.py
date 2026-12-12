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

"""Read recorded P1 missions on a CPU worker and verify terminal state and placement."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import re
import statistics

from hl_msgs.msg import MissionEvent, MissionStatus
from rclpy.serialization import deserialize_message
import rosbag2_py
from std_msgs.msg import Bool, Float64MultiArray, String
from tf2_msgs.msg import TFMessage
import yaml


TYPES = {
    '/hl/events': MissionEvent,
    '/hl/mission/status': MissionStatus,
    '/hl/safety/estop': Bool,
    '/hl/grasp_assist/state': String,
    '/hl/sim/scenario': String,
    '/hl/sim/ground_truth/poses': TFMessage,
    '/hl/perception/pose_error': Float64MultiArray,
}


def audit(row):
    path = Path(row['bag'])
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(TYPES)))
    scenarios, stops, statuses, events, states, poses, errors = [], [], [], [], [], [], []
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        msg = deserialize_message(data, TYPES[topic])
        if topic == '/hl/sim/scenario':
            scenarios.append(yaml.safe_load(msg.data))
        elif topic == '/hl/safety/estop':
            stops.append(msg.data)
        elif topic == '/hl/grasp_assist/state':
            states.append((stamp, msg.data.split(':')[-1].strip()))
        elif topic == '/hl/mission/status':
            if msg.state in (msg.SUCCEEDED, msg.FAILED, msg.CANCELED):
                statuses.append((msg.mission_id, msg.state))
        elif topic == '/hl/events':
            events.append((stamp, msg.mission_id, msg.name))
        elif topic == '/hl/perception/pose_error':
            errors.append((stamp, *msg.data[:2]))
        elif topic == '/hl/sim/ground_truth/poses':
            for tf in msg.transforms:
                if tf.child_frame_id == 'box':
                    poses.append((stamp, tf.transform))
    if not scenarios or any(s['seed'] != row['seed'] for s in scenarios):
        raise ValueError('scenario missing or seed mismatch')
    record = scenarios[-1]
    result = {'seed': row['seed'], 'bag': str(path), 'success': row['mission_success'],
              'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
              'box_mass_kg': record['box']['mass'], 'box_type': record['box']['kind'],
              'stops': any(stops), 'state': row['state'], 'ground_truth_count': len(poses)}
    with Path(row['kpi']).open(newline='') as stream:
        mission = next(csv.DictReader(stream))['mission_id']
    if set(statuses) != {(mission, getattr(MissionStatus, row['state']))}:
        raise ValueError('no matching terminal status')
    start = min(t for t, mid, name in events if mid == mission and name == 'MISSION_STARTED')
    terminal = 'MISSION_SUCCEEDED' if row['mission_success'] else 'MISSION_FAILED'
    end = max(t for t, mid, name in events if mid == mission and name == terminal)
    if not stops or not poses or (any(stops) and row['mission_success']):
        raise ValueError('missing safety or ground truth, or stop during success')
    samples = [(m, deg) for t, m, deg in errors if start <= t <= end]
    log_text = Path(row['log']).read_text(errors='replace')
    losses = re.findall(r'Number of messages lost on the transport layer: (\d+)', log_text)
    times = sorted(t for t, _ in poses if start <= t <= end)
    gaps = [b - a for a, b in zip([start] + times, times + [end])]
    result.update(transport_loss_count=sum(map(int, losses)), max_pose_gap_s=max(gaps) / 1e9,
                  fiducial_samples=len(samples),
                  median_position_m=statistics.median(m for m, _ in samples),
                  median_yaw_deg=statistics.median(deg for _, deg in samples))
    if row['mission_success']:
        attach = min(t for t, state in states if state == 'attached')
        detach = max(t for t, state in states if state == 'detached')
        if not attach < detach <= end:
            raise ValueError('no recorded grasp and release')
        height = record['box']['pose'][2]
        lifted_since, longest, previous = None, 0, None
        for stamp, pose in sorted(poses, key=lambda sample: sample[0]):
            if previous is not None and stamp - previous > 100_000_000:
                lifted_since = None
            previous = stamp
            if attach <= stamp < detach and pose.translation.z >= height + .02:
                if lifted_since is None:
                    lifted_since = stamp
                longest = max(longest, stamp - lifted_since)
            else:
                lifted_since = None
        slot = record['slot_pose']
        final = poses[-1][1]
        q, p = final.rotation, final.translation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.z**2 + q.y**2))
        yaw_error = abs(math.degrees(math.remainder(yaw - slot[3], 2 * math.pi)))
        tilt = math.degrees(math.acos(max(-1., min(1., 1 - 2 * (q.x**2 + q.y**2)))))
        delta = math.dist([p.x, p.y, p.z], slot[:3])
        result.update(hold_s=longest / 1e9, placement_error_m=delta,
                      placement_yaw_deg=yaw_error, tilt_deg=tilt)
        if longest < 2e9 or delta > .03 or yaw_error > 5. or tilt > 10.:
            raise ValueError(f'hold or placement failed in MCAP {result}')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('campaign', type=Path)
    args = parser.parse_args()
    report = json.loads(args.campaign.read_text())
    rows, failures = [], []
    for trial in report['trials']:
        try:
            rows.append(audit(trial))
        except (ValueError, KeyError, OSError, RuntimeError, StopIteration) as error:
            failures.append({'seed': trial['seed'], 'error': str(error)})
    summary = {'snapshot_id': report['snapshot_id'], 'checked': len(rows),
               'errors': failures, 'rows': rows}
    if rows:
        summary['transport_loss_counts'] = {r['seed']: r['transport_loss_count'] for r in rows
                                            if r['transport_loss_count']}
        summary['max_pose_gap_s'] = max(r['max_pose_gap_s'] for r in rows)
        for key in ('median_position_m', 'median_yaw_deg'):
            summary[key] = statistics.median(r[key] for r in rows)
    if sorted(r['seed'] for r in rows) != sorted(report['seeds']):
        failures.append({'error': 'missing or duplicated seed'})
    if len({r['sha256'] for r in rows}) != len(rows):
        failures.append({'error': 'duplicate MCAP'})
    path = args.campaign.parent / 'mcap_audit.json'
    path.write_text(json.dumps(summary, indent=2) + '\n')
    print(f'{len(rows)} recordings verified, {len(failures)} errors. See {path}')
    return int(bool(failures) or not rows or len(rows) != len(report['seeds']))


if __name__ == '__main__':
    raise SystemExit(main())
