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

"""Write per-mission KPI rows and an aggregate Markdown/JSON report."""

import csv
import datetime
import json
import math
import os
import pathlib
import re
import statistics
import subprocess
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from hl_common.node_main import run
from hl_msgs.msg import MissionEvent, MissionStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import Bool, Float64MultiArray, String
from vision_msgs.msg import Detection3DArray
import yaml

FIELDS = [
    'utc', 'mission_id', 'seed', 'success', 'state', 'cycle_time_s', 'cycle_sim_s',
    'detect_s', 'pick_s', 'place_s', 'steps_sim_s', 'grasp_mode', 'object_source',
    'locomotion_mode', 'git_sha', 'git_dirty',
    'failure_code', 'failure_reason', 'recoveries',
    'pose_error_median_m', 'pose_yaw_error_median_deg',
    'rgb_seen', 'depth_seen', 'lidar_seen', 'estop_seen', 'estop_engaged',
]

ACTIVE = (MissionStatus.RUNNING, MissionStatus.RECOVERING, MissionStatus.PAUSED)
PHASE_FIELDS = {
    'pick': 'pick_s',
    'place': 'place_s',
}


def _seconds(stamp):
    """Return a status stamp in seconds; the mission manager stamps in simulation time."""
    return stamp.sec + stamp.nanosec * 1e-9


def _percentile(values, percentile):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[max(0, min(len(ordered) - 1,
                              math.ceil(percentile * len(ordered)) - 1))]


def _wilson(successes, count, z=1.96):
    if not count:
        return [None, None]
    p = successes / count
    den = 1 + z*z/count
    center = (p + z*z/(2*count)) / den
    half = z * math.sqrt(p*(1-p)/count + z*z/(4*count*count)) / den
    return [max(0.0, center-half), min(1.0, center+half)]


class KpiLogger(Node):

    def __init__(self, **kwargs):
        super().__init__('hl_kpi_logger', **kwargs)
        root = pathlib.Path(os.environ.get('HL_WS', os.getcwd()))
        self.declare_parameter('output_dir', str(root / 'data' / 'kpi' / 'p1'))
        self.declare_parameter('default_grasp_mode', 'assisted')
        self.declare_parameter('object_source', 'sim_ground_truth')
        self.declare_parameter('locomotion_mode', 'pinned')
        self.output = pathlib.Path(self.get_parameter('output_dir').value)
        self.output.mkdir(parents=True, exist_ok=True)
        self.default_mode = str(self.get_parameter('default_grasp_mode').value)
        self.default_source = str(self.get_parameter('object_source').value)
        self.locomotion = str(self.get_parameter('locomotion_mode').value)
        self.git_sha, self.git_dirty = self._git_info(root)
        self.seed = ''
        self.current = None
        existing = self.output / 'trials.csv'
        if existing.exists():
            with existing.open(newline='') as stream:
                self.rows = list(csv.DictReader(stream))
            for row in self.rows:
                row['success'] = str(row.get('success', '')).lower() == 'true'
        else:
            self.rows = []
        self.last_error = None
        scenario_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                  reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/hl/sim/scenario', self._scenario, scenario_qos)
        self.estop_seen = self.estop_engaged = False
        self.create_subscription(Bool, '/hl/safety/estop', self._estop, scenario_qos)
        # Verify rendering once per launch without retaining raw streams in the bag.
        self.probes = {}
        for key, kind, topic in (
                ('rgb', Image, '/head_camera/color/image_raw'),
                ('depth', Image, '/head_camera/depth/image_raw'),
                ('lidar', PointCloud2, '/lidar/points')):
            self.probes[key] = self.create_subscription(
                kind, topic, lambda msg, key=key: self._probe(key, msg),
                qos_profile_sensor_data)
        self.create_subscription(MissionStatus, '/hl/mission/status', self._status, 20)
        self.create_subscription(MissionEvent, '/hl/events', self._event, 50)
        self.create_subscription(Detection3DArray, '/hl/objects', self._objects, 50)
        self.create_subscription(Float64MultiArray, '/hl/perception/pose_error',
                                 self._pose_error, 50)
        # The Stakeholder layout shows this table, live and in a recording.
        self.diagnostics_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_timer(1.0, self._publish_table)
        self.get_logger().info(f'writing mission KPIs under {self.output}')

    def _publish_table(self):
        """Publish the KPIs of the missions so far as one diagnostic status: a key-value table."""
        times = [float(row['cycle_sim_s']) for row in self.rows if row.get('cycle_sim_s') != '']
        successes = sum(row['success'] is True or str(row['success']).lower() == 'true'
                        for row in self.rows)
        last = self.rows[-1] if self.rows else None
        values = {
            'Locomotion': {'pinned': 'standing', 'planar': 'planar base (L1)',
                           'dynamic': 'walking (L3)'}.get(self.locomotion, self.locomotion),
            'Grasp': self.default_mode,
            'Object source': self.default_source,
            'Missions': str(len(self.rows)),
            'Delivered': f'{successes} of {len(self.rows)}',
            'Median time': f'{statistics.median(times):.1f} s' if times else 'n/a',
            'P90 time': f'{_percentile(times, 0.90):.1f} s' if times else 'n/a',
            'Last mission': f"{last['state']}, seed {last['seed']}" if last else 'none',
        }
        reasons = {}
        for row in self.rows:
            if str(row['success']).lower() != 'true':
                reason = row.get('failure_code') or row.get('failure_reason') or 'unspecified'
                reasons[reason] = reasons.get(reason, 0) + 1
        failures = ', '.join(f'{reason} x{count}' for reason, count in reasons.items())
        values['Failures'] = failures or 'none'
        status = DiagnosticStatus(level=DiagnosticStatus.OK, name='Mission KPIs',
                                  hardware_id='hl_kpi', message=values['Delivered'],
                                  values=[KeyValue(key=key, value=value)
                                          for key, value in values.items()])
        message = DiagnosticArray(status=[status])
        message.header.stamp = self.get_clock().now().to_msg()
        self.diagnostics_pub.publish(message)

    def _probe(self, key, msg):
        if msg.width and msg.height and len(msg.data) and key in self.probes:
            self.destroy_subscription(self.probes.pop(key))

    def _estop(self, msg):
        self.estop_seen = True
        self.estop_engaged |= msg.data

    def _git_info(self, root):
        try:
            sha = subprocess.run(['git', '-C', str(root), 'rev-parse', '--short', 'HEAD'],
                                 capture_output=True, text=True, timeout=5).stdout.strip()
            dirty = bool(subprocess.run(['git', '-C', str(root), 'status', '--porcelain'],
                                        capture_output=True, text=True, timeout=5).stdout.strip())
            return (sha or 'unknown'), dirty
        except (OSError, subprocess.TimeoutExpired):
            return 'unknown', True

    def _scenario(self, msg):
        try:
            self.seed = yaml.safe_load(msg.data)['seed']
        except Exception as error:  # noqa: BLE001
            self.get_logger().warning(f'cannot read scenario seed: {error}')

    def _new_mission(self, mission_id):
        seed = self.seed
        if seed == '':
            match = re.search(r'(?:^|_)seed_(\d+)(?:$|_)', mission_id)
            if match:
                seed = int(match.group(1))
        return {
            'utc': datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'),
            'mission_id': mission_id,
            'seed': seed,
            'success': False,
            'state': 'RUNNING',
            'cycle_time_s': 0.0,
            'cycle_sim_s': '',
            'detect_s': None,
            'pick_s': 0.0,
            'place_s': 0.0,
            'steps': {},
            'grasp_mode': self.default_mode,
            'object_source': self.default_source,
            'locomotion_mode': self.locomotion,
            'git_sha': self.git_sha,
            'git_dirty': str(self.git_dirty).lower(),
            'failure_code': '',
            'failure_reason': '',
            'recoveries': 0,
            'pose_errors': [],
            'yaw_errors': [],
            '_started': time.monotonic(),
            '_started_sim': None,
            '_phase': '',
            '_phase_started': None,
            '_phase_started_sim': None,
            '_detection_recorded': False,
        }

    def _event(self, msg):
        if msg.name == 'MISSION_STARTED':
            if self.current is None or self.current['mission_id'] != msg.mission_id:
                self.current = self._new_mission(msg.mission_id)
            for item in msg.detail.split(';'):
                if '=' in item:
                    key, value = [part.strip() for part in item.split('=', 1)]
                    if key == 'grasp_mode':
                        self.current['grasp_mode'] = value
                    elif key == 'object_source':
                        self.current['object_source'] = value
        elif msg.name == 'MISSION_FAILED':
            code, _, reason = msg.detail.partition(': ')
            failure = {'failure_code': code, 'failure_reason': reason or code}
            if self.current and msg.mission_id == self.current['mission_id']:
                self.current.update(failure)
            elif self.rows and msg.mission_id == self.rows[-1]['mission_id']:
                self.rows[-1].update(failure)     # the final status came first and ended the row
                self._write()
        elif (msg.name == 'RECOVERY' and self.current and
                msg.mission_id == self.current['mission_id']):
            self.current['recoveries'] += 1

    def _objects(self, msg):
        if (self.current and msg.detections and
                not self.current['_detection_recorded']):
            self.current['detect_s'] = round(
                max(0.0, time.monotonic() - self.current['_started']), 6)
            self.current['_detection_recorded'] = True

    def _pose_error(self, msg):
        if self.current and self.current['object_source'] == 'fiducial' and len(msg.data) >= 2:
            self.current['pose_errors'].append(float(msg.data[0]))
            self.current['yaw_errors'].append(float(msg.data[1]))

    def _status(self, msg):
        terminal = msg.state in (MissionStatus.SUCCEEDED, MissionStatus.FAILED,
                                 MissionStatus.CANCELED)
        now = time.monotonic()
        if msg.state in ACTIVE:
            if self.current is None or self.current['mission_id'] != msg.mission_id:
                self.current = self._new_mission(msg.mission_id)
            self._accumulate_phase(now, _seconds(msg.header.stamp))
            if self.current['_started_sim'] is None and _seconds(msg.header.stamp) > 0.0:
                self.current['_started_sim'] = _seconds(msg.header.stamp)
            paused = msg.state == MissionStatus.PAUSED
            self.current['_phase'] = 'paused' if paused else msg.current_step
            self.current['_phase_started'] = now
            self.current['_phase_started_sim'] = _seconds(msg.header.stamp)
            return
        if not terminal:
            return
        if self.current is None or self.current['mission_id'] != msg.mission_id:
            self.current = self._new_mission(msg.mission_id)
        self._accumulate_phase(now, _seconds(msg.header.stamp))
        row = dict(self.current)
        row['steps_sim_s'] = ';'.join(
            f'{step}={duration:.2f}' for step, duration in row.pop('steps').items())
        row['success'] = msg.state == MissionStatus.SUCCEEDED
        row['state'] = {MissionStatus.SUCCEEDED: 'SUCCEEDED', MissionStatus.FAILED: 'FAILED',
                        MissionStatus.CANCELED: 'CANCELED'}[msg.state]
        row['cycle_time_s'] = round(time.monotonic() - row.pop('_started'), 3)
        started_sim = row.pop('_started_sim')
        if started_sim is not None:
            row['cycle_sim_s'] = round(_seconds(msg.header.stamp) - started_sim, 3)
        row.pop('_phase', None)
        row.pop('_phase_started', None)
        row.pop('_phase_started_sim', None)
        errors = row.pop('pose_errors')
        yaw_errors = row.pop('yaw_errors')
        row['pose_error_median_m'] = statistics.median(errors) if errors else ''
        row['pose_yaw_error_median_deg'] = statistics.median(yaw_errors) if yaw_errors else ''
        row['failure_reason'] = '' if row['success'] else row['failure_reason'] or msg.message
        for key in ('rgb', 'depth', 'lidar'):
            row[key + '_seen'] = key not in self.probes
        row.update(estop_seen=self.estop_seen, estop_engaged=self.estop_engaged)
        row['utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds')
        for key in ('detect_s', 'pick_s', 'place_s'):
            if row[key] is not None:
                row[key] = round(row[key], 3)
        self.rows.append(row)
        self._write()
        self.current = None

    def _accumulate_phase(self, now, now_sim):
        if self.current is None or self.current['_phase_started'] is None:
            return
        steps, step = self.current['steps'], self.current['_phase']
        steps[step] = steps.get(step, 0.0) + max(0.0, now_sim - self.current['_phase_started_sim'])
        field = PHASE_FIELDS.get(self.current['_phase'])
        if field:
            self.current[field] += max(0.0, now - self.current['_phase_started'])

    def _write(self):
        csv_path = self.output / 'trials.csv'
        with csv_path.open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=FIELDS)
            writer.writeheader()
            for row in self.rows:
                writer.writerow({field: row.get(field, '') for field in FIELDS})
        successes = sum(row['success'] is True or str(row['success']).lower() == 'true'
                        for row in self.rows)
        count = len(self.rows)
        cycle_times = [float(row['cycle_time_s']) for row in self.rows]
        pose_errors = [float(row['pose_error_median_m']) for row in self.rows
                       if row['pose_error_median_m'] != '']
        yaw_errors = [float(row['pose_yaw_error_median_deg']) for row in self.rows
                      if row['pose_yaw_error_median_deg'] != '']
        report = {
            'generated_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
            'git_sha': self.git_sha,
            'git_dirty': self.git_dirty,
            'trials': count,
            'successes': successes,
            'success_rate': successes / count if count else None,
            'success_rate_wilson_95': _wilson(successes, count),
            'cycle_time_median_s': statistics.median(cycle_times) if cycle_times else None,
            'cycle_time_p90_s': _percentile(cycle_times, 0.90),
            'fiducial_position_error_median_m': statistics.median(pose_errors)
            if pose_errors else None,
            'fiducial_yaw_error_median_deg': statistics.median(yaw_errors)
            if yaw_errors else None,
            'failure_reasons': {},
            'rows': [{field: row.get(field, '') for field in FIELDS} for row in self.rows],
        }
        for row in self.rows:
            if not row['success']:
                reason = row['failure_reason'] or 'unspecified'
                report['failure_reasons'][reason] = report['failure_reasons'].get(reason, 0) + 1
        (self.output / 'kpi_report.json').write_text(json.dumps(report, indent=2) + '\n')
        interval = report['success_rate_wilson_95']
        ci = 'n/a' if interval[0] is None else f'{interval[0]:.1%}–{interval[1]:.1%}'
        success_rate = f'{report["success_rate"]:.1%}' if count else 'n/a'
        lines = [
            '# Mission KPI report', '',
            f"Generated: {report['generated_utc']}",
            f'Git: `{self.git_sha}` (dirty={str(self.git_dirty).lower()})', '',
            '| Trials | Successes | Rate | Wilson 95% CI | Median time | P90 time |',
            '|---:|---:|---:|---:|---:|---:|',
            f'| {count} | {successes} | {success_rate} | '
            f'{ci} | {report["cycle_time_median_s"] if cycle_times else "n/a"} s | '
            f'{report["cycle_time_p90_s"] if cycle_times else "n/a"} s |', '',
        ]
        if pose_errors:
            lines += [f'Fiducial median position error: {statistics.median(pose_errors):.4f} m',
                      f'Fiducial median yaw error: {statistics.median(yaw_errors):.3f}°', '']
        lines += ['## Per-trial results', '',
                  '| Seed | Result | Grasp | Source | Time (s) | Failure |',
                  '|---:|---|---|---|---:|---|']
        for row in self.rows:
            lines.append(f"| {row['seed']} | {row['state']} | {row['grasp_mode']} | "
                         f"{row['object_source']} | {row['cycle_time_s']} | "
                         f"{row['failure_reason']} |")
        (self.output / 'kpi_report.md').write_text('\n'.join(lines) + '\n')


if __name__ == '__main__':
    run(KpiLogger)
