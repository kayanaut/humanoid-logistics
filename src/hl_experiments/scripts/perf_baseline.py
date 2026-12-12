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
Performance baseline of the simulation (WP0.7, gate G0: RTF >= 0.8 with camera and LiDAR on).

    ros2 run hl_experiments perf_baseline.py [--duration 60] [--warmup 10]
        [--configs NAME ...] [--json results.json] [--report docs/performance/p0_baseline.md]

Runs hl_bringup/sim.launch.py once per configuration (sensors x controller_manager rate x
headless/GUI x observability x world: the P0 cell or a seeded P1 scenario), each in its own ROS
domain and Gazebo partition, and measures
over `duration` seconds of simulation time after `warmup` seconds:

* real-time factor: simulation time advanced per wall-clock second, from the HAL statistics
  (/hl/hal/stats carries the simulation time; the wall clock is this script's);
* HAL write() and read() rates per simulated second (PD at the physics rate, read() at the
  controller_manager rate);
* topic rates per simulated second (camera, depth, LiDAR, joint states, IMU), counted with raw
  subscriptions so the measurement itself stays cheap;
* CPU (% of one core) and resident memory of the Gazebo server, all processes of the run, and
  the GPU utilisation and memory (nvidia-smi), sampled once per second.
"""

import argparse
import datetime
import json
import os
import pathlib
import platform
import shutil
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
import psutil
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

TOPICS = {
    '/head_camera/color/image_raw': 'sensor_msgs/msg/Image',
    '/head_camera/depth/image_raw': 'sensor_msgs/msg/Image',
    '/lidar/points': 'sensor_msgs/msg/PointCloud2',
    '/joint_states': 'sensor_msgs/msg/JointState',
    '/imu/data': 'sensor_msgs/msg/Imu',
}

# name: launch arguments
CONFIGS = {
    'none_500': {'camera': False, 'lidar': False, 'cm_rate': 500, 'headless': True},
    'camera_500': {'camera': True, 'lidar': False, 'cm_rate': 500, 'headless': True},
    'lidar_500': {'camera': False, 'lidar': True, 'cm_rate': 500, 'headless': True},
    'camera_lidar_500': {'camera': True, 'lidar': True, 'cm_rate': 500, 'headless': True},
    'none_1000': {'camera': False, 'lidar': False, 'cm_rate': 1000, 'headless': True},
    'camera_lidar_1000': {'camera': True, 'lidar': True, 'cm_rate': 1000, 'headless': True},
    'camera_lidar_500_observed': {'camera': True, 'lidar': True, 'cm_rate': 500,
                                  'headless': True, 'foxglove': True, 'record': True},
    'camera_lidar_500_gui': {'camera': True, 'lidar': True, 'cm_rate': 500, 'headless': False},
    # P1 (WP1.1): the seeded pick-and-place cell instead of the P0 cell.
    'p1_camera_lidar_500': {'camera': True, 'lidar': True, 'cm_rate': 500, 'headless': True,
                            'scenario': 'p1_cell', 'seed': 7},
    'p1_camera_lidar_500_observed': {'camera': True, 'lidar': True, 'cm_rate': 500,
                                     'headless': True, 'foxglove': True, 'record': True,
                                     'scenario': 'p1_cell', 'seed': 7},
}
P0_WORLD = 'cell.sdf'  # hl_gazebo/worlds: the world of the P0 baseline


def launch_arguments(config):
    args = {'foxglove': False, 'record': False, **config}
    if 'scenario' not in args:
        world = pathlib.Path(get_package_share_directory('hl_gazebo')) / 'worlds' / P0_WORLD
        args['world'] = str(world)
    return [f'{k}:={str(v).lower() if isinstance(v, bool) else v}' for k, v in args.items()]


def machine_info():
    info = {'cpu': platform.processor(), 'cores': psutil.cpu_count(),
            'ram_gb': round(psutil.virtual_memory().total / 2**30, 1),
            'kernel': platform.release()}
    try:
        with open('/proc/cpuinfo') as f:
            info['cpu'] = next(line.split(':', 1)[1].strip() for line in f
                               if line.startswith('model name'))
    except (OSError, StopIteration):
        pass
    gpu = nvidia_smi('name,driver_version,memory.total')
    if gpu:
        info['gpu'] = gpu
    return info


def nvidia_smi(fields):
    try:
        out = subprocess.run(
            ['nvidia-smi', f'--query-gpu={fields}', '--format=csv,noheader,nounits'],
            capture_output=True, text=True, timeout=5)
        return out.stdout.strip().splitlines()[0] if out.returncode == 0 else None
    except (OSError, subprocess.TimeoutExpired, IndexError):
        return None


class Probe:
    """Subscribes to the HAL statistics and counts messages on the sensor topics."""

    def __init__(self, node):
        self.node = node
        self.stats = []  # (wall time, {key: value})
        self.counts = {t: 0 for t in TOPICS}
        self.counting = False
        node.create_subscription(DiagnosticArray, '/hl/hal/stats', self.on_stats, 10)
        # Reliable, like the recorder: best effort drops fragmented images on the way.
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        for topic, type_name in TOPICS.items():
            node.create_subscription(get_message(type_name), topic,
                                     lambda _, t=topic: self.count(t), qos, raw=True)

    def count(self, topic):
        if self.counting:
            self.counts[topic] += 1

    def on_stats(self, msg):
        values = {kv.key: kv.value for status in msg.status for kv in status.values}
        self.stats.append((time.monotonic(), values))

    def sim_time(self):
        return float(self.stats[-1][1]['sim_time']) if self.stats else 0.0


def process_tree(root):
    try:
        parent = psutil.Process(root)
        return [parent] + parent.children(recursive=True)
    except psutil.NoSuchProcess:
        return []


def run_config(name, config, duration, warmup, domain):
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), GZ_PARTITION=f'hl_perf_{name}')
    command = ['ros2', 'launch', 'hl_bringup', 'sim.launch.py', *launch_arguments(config)]
    if config.get('record'):
        command.append(f'record_label:=perf_{name}')
    log = open(f'/tmp/hl_perf_{name}.log', 'w')
    launch = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT,
                              start_new_session=True)
    rclpy.init(domain_id=domain)
    node = rclpy.create_node(f'perf_probe_{name}')
    probe = Probe(node)
    result = {'name': name, 'config': config}
    try:
        deadline = time.monotonic() + 240
        while probe.sim_time() < warmup and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if probe.sim_time() < warmup:
            raise RuntimeError(f'{name}: simulation did not start (see /tmp/hl_perf_{name}.log)')
        start_sim, start_wall = probe.sim_time(), time.monotonic()
        probe.counting = True
        first_stats = len(probe.stats)
        cpu, rss, gz_cpu, gz_rss, gpu = [], [], [], [], []
        processes = {p.pid: p for p in process_tree(launch.pid)}
        for p in processes.values():
            p.cpu_percent(None)
        next_sample = time.monotonic() + 1.0
        while probe.sim_time() - start_sim < duration:
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() >= next_sample:
                next_sample += 1.0
                for p in process_tree(launch.pid):
                    if p.pid not in processes:
                        processes[p.pid] = p
                        p.cpu_percent(None)
                total_cpu = total_rss = server_cpu = server_rss = 0.0
                for p in list(processes.values()):
                    try:
                        c, m = p.cpu_percent(None), p.memory_info().rss
                        cmdline = ' '.join(p.cmdline())
                    except psutil.NoSuchProcess:
                        continue
                    total_cpu += c
                    total_rss += m
                    if 'gz sim' in cmdline:
                        server_cpu += c
                        server_rss = max(server_rss, m)
                cpu.append(total_cpu)
                rss.append(total_rss)
                gz_cpu.append(server_cpu)
                gz_rss.append(server_rss)
                sample = nvidia_smi('utilization.gpu,memory.used')
                if sample:
                    gpu.append([float(v) for v in sample.split(',')])
            if time.monotonic() - start_wall > 10 * duration + 60:
                raise RuntimeError(f'{name}: too slow')
        probe.counting = False
        end_sim, end_wall = probe.sim_time(), time.monotonic()
        window = probe.stats[first_stats:]
        sim = end_sim - start_sim

        def mean(key):
            values = [float(v[key]) for _, v in window if key in v]
            return sum(values) / len(values) if values else None
        result.update({
            'sim_s': sim, 'wall_s': end_wall - start_wall,
            'rtf': sim / (end_wall - start_wall),
            'rtf_min_1s': min(float(v['real_time_factor']) for _, v in window),
            'hal_write_hz': mean('write_rate_hz'), 'hal_read_hz': mean('read_rate_hz'),
            'saturated_steps': sum(int(v.get('saturated_steps', 0)) for _, v in window),
            'topic_hz': {t: c / sim for t, c in probe.counts.items()},
            'cpu_percent': sum(cpu) / len(cpu) if cpu else None,
            'gz_cpu_percent': sum(gz_cpu) / len(gz_cpu) if gz_cpu else None,
            'rss_gb': max(rss) / 2**30 if rss else None,
            'gz_rss_gb': max(gz_rss) / 2**30 if gz_rss else None,
            'gpu_util_percent': sum(g[0] for g in gpu) / len(gpu) if gpu else None,
            'gpu_mem_mb': max(g[1] for g in gpu) if gpu else None,
        })
    finally:
        node.destroy_node()
        rclpy.shutdown()
        try:
            os.killpg(launch.pid, signal.SIGINT)
            launch.wait(timeout=40)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)
            launch.wait()
        except ProcessLookupError:
            pass
        log.close()
    if config.get('record'):
        # The recording only measures the observability cost; it is not kept.
        bags = pathlib.Path(os.environ.get('HL_WS', os.getcwd())) / 'data' / 'bags'
        for bag in bags.glob(f'*_perf_{name}'):
            size = sum(f.stat().st_size for f in bag.glob('*.mcap'))
            if 'sim_s' in result:
                result['bag_mb_per_sim_s'] = size / 2**20 / result['sim_s']
            shutil.rmtree(bag)
    return result


def fmt(value, digits=1):
    return '—' if value is None else f'{value:.{digits}f}'


def report(results, info, args):
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y-%m-%d %H:%M UTC')
    lines = [
        '| configuration | camera | LiDAR | CM [Hz] | GUI | RTF | min RTF (1 s) '
        '| HAL write / read [Hz] | camera / depth / LiDAR [Hz] | joint states / IMU [Hz] '
        '| CPU all / gz [% core] | RAM all / gz [GB] | GPU [%] / [MB] |',
        '|---|---|---|---|---|---|---|---|---|---|---|---|---|',
    ]
    for r in results:
        c, hz = r['config'], r.get('topic_hz', {})
        if 'error' in r:
            lines.append(f"| {r['name']} | | | | | failed: {r['error']} |||||||")
            continue
        observed = ''
        if c.get('record'):
            observed = f" + Foxglove + MCAP ({fmt(r.get('bag_mb_per_sim_s'), 0)} MB/s)"
        lines.append(
            f"| {r['name']}{observed} | {'on' if c['camera'] else 'off'} "
            f"| {'on' if c['lidar'] else 'off'} | {c['cm_rate']} "
            f"| {'no' if c['headless'] else 'yes'} | **{fmt(r['rtf'], 2)}** "
            f"| {fmt(r['rtf_min_1s'], 2)} "
            f"| {fmt(r['hal_write_hz'], 0)} / {fmt(r['hal_read_hz'], 0)} "
            f"| {fmt(hz.get('/head_camera/color/image_raw'))} / "
            f"{fmt(hz.get('/head_camera/depth/image_raw'))} / {fmt(hz.get('/lidar/points'))} "
            f"| {fmt(hz.get('/joint_states'), 0)} / {fmt(hz.get('/imu/data'), 0)} "
            f"| {fmt(r['cpu_percent'], 0)} / {fmt(r['gz_cpu_percent'], 0)} "
            f"| {fmt(r['rss_gb'], 2)} / {fmt(r['gz_rss_gb'], 2)} "
            f"| {fmt(r['gpu_util_percent'], 0)} / {fmt(r['gpu_mem_mb'], 0)} |")
    header = [
        f'Measured {stamp} with `perf_baseline.py --duration {args.duration} '
        f'--warmup {args.warmup}` on: {info.get("cpu")} ({info.get("cores")} threads), '
        f'{info.get("ram_gb")} GB RAM, GPU {info.get("gpu", "n/a")}, kernel {info.get("kernel")}.',
        '',
    ]
    return '\n'.join(header + lines) + '\n'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('--duration', type=float, default=60.0, help='simulated seconds')
    parser.add_argument('--warmup', type=float, default=10.0, help='simulated seconds')
    parser.add_argument('--configs', nargs='*', default=list(CONFIGS), choices=list(CONFIGS))
    parser.add_argument('--json', type=pathlib.Path)
    parser.add_argument('--table', type=pathlib.Path, help='write the markdown table here')
    parser.add_argument('--domain', type=int, default=71, help='first ROS domain to use')
    parser.add_argument('--update', action='store_true',
                        help='keep the other runs in --json; replace only the ones measured now')
    args = parser.parse_args(argv)

    info = machine_info()
    results = []
    previous = {}
    if args.update and args.json and args.json.exists():
        previous = {r['name']: r for r in json.loads(args.json.read_text())['results']}
    for index, name in enumerate(args.configs):
        print(f'[{index + 1}/{len(args.configs)}] {name} ...', flush=True)
        try:
            result = run_config(name, CONFIGS[name], args.duration, args.warmup,
                                args.domain + index)
        except Exception as error:  # keep going: one failed configuration is a result too
            result = {'name': name, 'config': CONFIGS[name], 'error': str(error)}
        print(json.dumps(result), flush=True)
        results.append(result)
        time.sleep(5.0)
    measured = {r['name'] for r in results}
    merged = {**previous, **{r['name']: r for r in results}}
    results = [merged[name] for name in CONFIGS if name in merged]
    table = report(results, info, args)
    print(table)
    if args.json:
        args.json.write_text(json.dumps({'machine': info, 'results': results}, indent=1))
    if args.table:
        args.table.write_text(table)
    return 0 if all('error' not in r for r in results if r['name'] in measured) else 1


if __name__ == '__main__':
    sys.exit(main())
