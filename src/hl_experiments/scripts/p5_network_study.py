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
Network fault study (roadmap WP5.3): driving commands and safety signals over an impaired link.

Two containers share a private Docker network. The robot side runs the real velocity gate, safety
supervisor and Foxglove bridge, with a stub instead of the controllers; no simulator runs. The
operator side sends teleoperation commands, the mission heartbeat and E-stop requests, either as a
ROS node or as a Foxglove WebSocket client. `tc netem` impairs both ends of the link.

    python3 src/hl_experiments/scripts/p5_network_study.py run --output build/netstudy

`robot` and `operator` are what `run` starts inside the containers, and `summarize` recomputes the
figures of an earlier run.
"""

import argparse
import asyncio
import json
import pathlib
import shutil
import struct
import subprocess
import sys
import time

SPEED = 0.2              # m/s, the walking command
RATE = 20.0              # Hz, commands and heartbeat; the mission manager publishes at 20 Hz
GATE_TIMEOUT = 0.3       # s, the velocity gate stops after this silence
HEARTBEAT_TIMEOUT = 1.5  # s, the safety supervisor latches the stop after this silence
PRESS_GAP = 1.0          # s between the answer to an E-stop request and the next one
PRESS_TIMEOUT = 15.0     # s without an answer counts as a lost request
IMAGE = 'humanoid-logistics/netem:jazzy'
NETWORK = 'hl-netstudy'
ROBOT, OPERATOR = 'hl-netstudy-robot', 'hl-netstudy-operator'
WORKSPACE = '/workspaces/humanoid-logistics'
BASE_IMAGE = 'humanoid-logistics/dev:jazzy'
# One-way values: netem impairs the sending side of each container.
CONDITIONS = (
    ('no impairment', ()),
    ('25 ms', ('delay', '25ms')),
    ('50 ms', ('delay', '50ms')),
    ('100 ms', ('delay', '100ms')),
    ('200 ms', ('delay', '200ms')),
    ('50 ms, 30 ms jitter', ('delay', '50ms', '30ms', 'distribution', 'normal')),
    ('25 ms, 1% loss', ('delay', '25ms', 'loss', '1%')),
    ('25 ms, 5% loss', ('delay', '25ms', 'loss', '5%')),
    ('25 ms, 10% loss', ('delay', '25ms', 'loss', '10%')),
)
TRANSPORTS = ('dds', 'websocket')


class Log:
    """One JSON record per line, with the monotonic clock that both containers share."""

    def __init__(self, path):
        self.stream = open(path, 'a', buffering=1)

    def __call__(self, kind, **fields):
        self.stream.write(json.dumps({'kind': kind, 't': time.monotonic_ns(), **fields}) + '\n')


# -- robot side --------------------------------------------------------------------------------
def robot(args):
    """Stand in for the controllers, record what arrives and release every E-stop."""
    from controller_manager_msgs.msg import ControllerState
    from controller_manager_msgs.srv import ListControllers, SwitchController
    from geometry_msgs.msg import TwistStamped
    from hl_msgs.msg import MissionEvent, MissionStatus
    from hl_msgs.srv import SetEStop
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool

    log = Log(args.log)
    rclpy.init()
    node = Node('network_study_robot')
    states = {'legs_freeze_controller': 'active', 'upper_body_trajectory_controller': 'active',
              'arms_freeze_controller': 'inactive', 'waist_yaw_freeze_controller': 'inactive'}

    def list_controllers(_request, response):
        response.controller = [ControllerState(name=n, state=s) for n, s in states.items()]
        return response

    def switch_controller(request, response):
        states.update({name: 'active' for name in request.activate_controllers})
        states.update({name: 'inactive' for name in request.deactivate_controllers})
        response.ok = True
        return response

    node.create_service(ListControllers, '/controller_manager/list_controllers', list_controllers)
    node.create_service(SwitchController, '/controller_manager/switch_controller',
                        switch_controller)
    joints = node.create_publisher(JointState, '/joint_states', 10)
    node.create_timer(0.02, lambda: joints.publish(JointState()))

    def command(msg):
        log('command', sent=msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
            moving=msg.twist.linear.x != 0.0)

    node.create_subscription(TwistStamped, '/cmd_vel', command, 100)
    node.create_subscription(MissionStatus, '/hl/mission/status', lambda _msg: log('heartbeat'),
                             10)
    latched = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(MissionEvent, '/hl/events',
                             lambda msg: log('event', name=msg.name, detail=msg.detail), latched)
    reset = node.create_client(SetEStop, '/hl/safety/reset')
    lock = {'engaged': False, 'since': 0.0}

    def estop(msg):
        if msg.data and not lock['engaged']:
            lock['since'] = time.monotonic()
        lock['engaged'] = msg.data

    def release():
        if lock['engaged'] and time.monotonic() - lock['since'] > 0.3:
            reset.call_async(SetEStop.Request(engaged=False, reason='network study'))

    node.create_subscription(Bool, '/hl/safety/estop', estop, latched)
    node.create_timer(0.2, release)
    rclpy.spin(node)


# -- operator side -----------------------------------------------------------------------------
def read_mode(path):
    try:
        return pathlib.Path(path).read_text().strip()
    except OSError:
        return ''


class Presses:
    """Send one E-stop request at a time, so that each answer belongs to one request."""

    def __init__(self, log, prefix):
        self.log, self.prefix = log, prefix
        self.count = 0
        self.pending = None       # (reason, time sent)
        self.next = 0.0

    def due(self, mode):
        """Return the reason of a new request, or None."""
        now = time.monotonic()
        if self.pending and now - self.pending[1] > PRESS_TIMEOUT:
            self.log('lost', reason=self.pending[0])
            self.pending = None
        if mode != 'estop' or self.pending or now < self.next:
            return None
        self.count += 1
        self.pending = (f'{self.prefix} press {self.count}', now)
        self.log('press', reason=self.pending[0])
        return self.pending[0]

    def answered(self):
        if self.pending:
            self.log('answer', reason=self.pending[0])
            self.pending = None
        self.next = time.monotonic() + PRESS_GAP


def operator_dds(args):
    from geometry_msgs.msg import TwistStamped
    from hl_msgs.msg import MissionStatus
    from hl_msgs.srv import SetEStop
    import rclpy
    from rclpy.node import Node

    log = Log(args.log)
    rclpy.init()
    node = Node('network_study_operator')
    commands = node.create_publisher(TwistStamped, '/cmd_vel_teleop', 1)
    heartbeat = node.create_publisher(MissionStatus, '/hl/mission/status', 10)
    estop = node.create_client(SetEStop, '/hl/safety/set_estop')
    presses = Presses(log, 'dds')

    def tick():
        mode = read_mode(args.mode_file)
        if mode == 'quit':
            heartbeat.publish(MissionStatus(state=MissionStatus.IDLE))
            raise SystemExit
        if mode not in ('drive', 'estop', 'pause'):
            return
        heartbeat.publish(MissionStatus(state=MissionStatus.RUNNING))
        if mode == 'pause':      # the stick is released: the gate asks for this after a reset
            return
        msg = TwistStamped()
        now = time.monotonic_ns()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now, 10**9)
        msg.twist.linear.x = SPEED
        commands.publish(msg)
        log('send', sent=now)
        reason = presses.due(mode)
        if reason and estop.service_is_ready():
            estop.call_async(SetEStop.Request(engaged=True, reason=reason)).add_done_callback(
                lambda _future: presses.answered())

    node.create_timer(1.0 / RATE, tick)
    try:
        rclpy.spin(node)
    except SystemExit:
        time.sleep(1.0)      # let the IDLE status leave


async def operator_websocket(args):
    """Drive and stop as the Foxglove app does: over one WebSocket (TCP) to the bridge."""
    from geometry_msgs.msg import TwistStamped
    from hl_msgs.srv import SetEStop
    from rclpy.serialization import serialize_message
    import websockets

    log = Log(args.log)
    presses = Presses(log, 'websocket')
    protocols = ['foxglove.sdk.v1', 'foxglove.websocket.v1']
    async with websockets.connect(args.url, subprotocols=protocols, max_size=None,
                                  ping_interval=None) as socket:
        service = None
        while service is None:
            frame = await asyncio.wait_for(socket.recv(), 30.0)
            if isinstance(frame, str):
                message = json.loads(frame)
                if message.get('op') == 'advertiseServices':
                    service = next((s['id'] for s in message['services']
                                    if s['name'] == '/hl/safety/set_estop'), None)
        await socket.send(json.dumps({'op': 'advertise', 'channels': [{
            'id': 1, 'topic': '/cmd_vel_teleop', 'encoding': 'cdr',
            'schemaName': 'geometry_msgs/msg/TwistStamped'}]}))

        async def receive():
            async for frame in socket:
                if isinstance(frame, bytes) and frame and frame[0] == 0x03:
                    presses.answered()
                elif isinstance(frame, str) and 'serviceCallFailure' in frame:
                    log('failure', detail=frame)

        receiver = asyncio.create_task(receive())
        due = time.monotonic()
        while (mode := read_mode(args.mode_file)) != 'quit':
            if mode in ('drive', 'estop'):
                msg = TwistStamped()
                now = time.monotonic_ns()
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now, 10**9)
                msg.twist.linear.x = SPEED
                log('send', sent=now)
                await socket.send(struct.pack('<BI', 0x01, 1) + serialize_message(msg))
                reason = presses.due(mode)
                if reason:
                    payload = serialize_message(SetEStop.Request(engaged=True, reason=reason))
                    await socket.send(struct.pack('<BIII', 0x02, service, presses.count, 3)
                                      + b'cdr' + payload)
            due += 1.0 / RATE
            await asyncio.sleep(max(0.0, due - time.monotonic()))
        receiver.cancel()


# -- figures -----------------------------------------------------------------------------------
def percentile(values, share):
    """Return the value below which `share` of the sorted values lie (nearest rank)."""
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(share * len(ordered)))]


def milliseconds(nanoseconds):
    return round(nanoseconds / 1e6, 1)


def longest_gap(times, start, end):
    """Return the longest silence [ns] in [start, end], edges included."""
    marks = [start, *sorted(t for t in times if start <= t <= end), end]
    return max(b - a for a, b in zip(marks, marks[1:]))


def drive_figures(window, operator, robot_records):
    start, end = window['start'], window['end']
    sent = {r['sent'] for r in operator if r['kind'] == 'send' and start <= r['sent'] <= end}
    arrived = [r for r in robot_records if r['kind'] == 'command']
    delays = [r['t'] - r['sent'] for r in arrived if r['moving'] and r['sent'] in sent]
    inside = [r for r in arrived if start <= r['t'] <= end]
    beats = [r['t'] for r in robot_records if r['kind'] == 'heartbeat']
    figures = {
        'sent': len(sent), 'delivered': len(delays),
        'delay_ms': None if not delays else {
            'median': milliseconds(percentile(delays, 0.5)),
            'p99': milliseconds(percentile(delays, 0.99)),
            'max': milliseconds(max(delays))},
        'gate_stops': sum(not r['moving'] for r in inside),
        'longest_command_gap_ms': milliseconds(
            longest_gap([r['t'] for r in inside if r['moving']], start, end)),
        'false_estops': [r['detail'] for r in robot_records if r['kind'] == 'event'
                         and r['name'] == 'ESTOP_ENGAGED' and start <= r['t'] <= end],
    }
    if window['transport'] == 'dds':
        figures['longest_heartbeat_gap_ms'] = milliseconds(longest_gap(beats, start, end))
    return figures


def estop_figures(window, operator, robot_records):
    start, end = window['start'], window['end']
    engaged = {}
    for r in robot_records:
        if r['kind'] == 'event' and r['name'] == 'ESTOP_ENGAGED':
            engaged.setdefault(r['detail'], r['t'])
    presses = [r for r in operator if r['kind'] == 'press' and start <= r['t'] <= end]
    delays = [engaged[p['reason']] - p['t'] for p in presses if p['reason'] in engaged]
    return {
        'pressed': len(presses), 'arrived': len(delays),
        'stop_ms': None if not delays else {
            'median': milliseconds(percentile(delays, 0.5)), 'max': milliseconds(max(delays))},
        # What the walking robot still covers at 0.2 m/s before the stop reaches it.
        'walked_on_m_max': None if not delays else round(SPEED * max(delays) / 1e9, 3),
    }


def summarize(output):
    """Return one row per transport and condition from the logs of a run."""
    def records(name):
        path = output / name
        lines = path.read_text().splitlines() if path.exists() else []
        return [json.loads(line) for line in lines]

    robot_records = records('robot.jsonl')
    operators = {t: records(f'operator_{t}.jsonl') for t in TRANSPORTS}
    rows = {}
    for window in records('phases.jsonl'):
        key = (window['transport'], window['condition'])
        row = rows.setdefault(key, {'transport': key[0], 'condition': key[1],
                                    'netem': window['netem']})
        figures = drive_figures if window['phase'] == 'drive' else estop_figures
        row[window['phase']] = figures(window, operators[window['transport']], robot_records)
    return list(rows.values())


# -- the run on the host -----------------------------------------------------------------------
def docker(*arguments, check=True, **options):
    return subprocess.run(['docker', *arguments], check=check, **options)


def netem(container, settings):
    docker('exec', '--user', 'root', container, 'tc', 'qdisc', 'replace', 'dev', 'eth0', 'root',
           'netem', *(settings or ('delay', '0ms')))


def start_container(name, output, tree, command):
    # Lines, not `&&`: a `&` in the command would otherwise put the setup in the background.
    script = f'source /opt/ros/jazzy/setup.bash\nsource install/setup.bash\n{command}'
    docker('run', '--detach', '--init', '--name', name, '--network', NETWORK,
           '--cap-add', 'NET_ADMIN', '--memory', '2g', '--workdir', WORKSPACE,
           '--env', 'ROS_DOMAIN_ID=77', '--env', 'ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET',
           '--volume', f'{tree}:{WORKSPACE}:ro', '--volume', f'{output}:/study',
           '--entrypoint', 'bash', IMAGE, '-c', script, stdout=subprocess.DEVNULL)


def alive(name):
    state = docker('inspect', '--format', '{{.State.Running}}', name, capture_output=True,
                   text=True, check=False)
    return state.stdout.strip() == 'true'


def run(args):
    output, tree = args.output.resolve(), args.tree.resolve()
    if output.exists() and any(output.iterdir()):
        raise SystemExit(f'{output} is not empty')
    output.mkdir(parents=True, exist_ok=True)
    shutil.copy(__file__, output / 'study.py')
    docker('build', '--quiet', '--tag', IMAGE, '-', input=(
        f'FROM {BASE_IMAGE}\nUSER root\nRUN apt-get update && '
        'apt-get install -y --no-install-recommends iproute2\nUSER dev\n'), text=True)
    mode = output / 'mode'
    phases = Log(output / 'phases.jsonl')

    def operator_command(transport):
        return (f'python3 /study/study.py operator --transport {transport} '
                f'--url ws://{ROBOT}:8765 --mode-file /study/mode '
                f'--log /study/operator_{transport}.jsonl')

    docker('network', 'create', '--internal', NETWORK, stdout=subprocess.DEVNULL)
    try:
        start_container(ROBOT, output, tree, (
            'ros2 run hl_safety safety_supervisor.py & ros2 run hl_navigation cmd_vel_gate & '
            'ros2 run foxglove_bridge foxglove_bridge --ros-args -p address:=0.0.0.0 & '
            'exec python3 /study/study.py robot --log /study/robot.jsonl'))
        for transport in TRANSPORTS:
            mode.write_text('idle')
            time.sleep(12.0)       # the watchdogs have a grace period after their start
            start_container(OPERATOR, output, tree, f'exec {operator_command(transport)}')
            mode.write_text('drive')
            time.sleep(8.0)        # discovery or connection, before the link is impaired
            for name, settings in CONDITIONS:
                for container in (ROBOT, OPERATOR):
                    netem(container, settings)
                # After a reset the gate passes a source only once it has paused (architecture §8).
                mode.write_text('pause')
                time.sleep(2.0)
                for phase, seconds in (('drive', args.drive), ('estop', args.estop)):
                    mode.write_text(phase)
                    time.sleep(args.settle)
                    start = time.monotonic_ns()
                    time.sleep(seconds)
                    phases('window', transport=transport, condition=name, phase=phase,
                           netem=' '.join(settings), start=start, end=time.monotonic_ns())
                    if not (alive(ROBOT) and alive(OPERATOR)):
                        raise SystemExit(f'a container ended during {transport}, {name}')
                print(f'NET_CONDITION {transport} "{name}" done', flush=True)
            for container in (ROBOT, OPERATOR):
                netem(container, ())
            mode.write_text('quit')
            docker('wait', OPERATOR, stdout=subprocess.DEVNULL, timeout=30)
            docker('rm', '--force', OPERATOR, stdout=subprocess.DEVNULL)
    finally:
        for name in (OPERATOR, ROBOT):
            logs = docker('logs', name, capture_output=True, text=True, check=False)
            (output / f'{name}.log').write_text(logs.stdout + logs.stderr)
            docker('rm', '--force', name, capture_output=True, check=False)
        docker('network', 'rm', NETWORK, capture_output=True, check=False)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    parser.add_argument('command', choices=('run', 'robot', 'operator', 'summarize'))
    parser.add_argument('--output', type=pathlib.Path, help='directory of the logs')
    parser.add_argument('--tree', type=pathlib.Path, default=pathlib.Path('.'),
                        help='a built working tree, mounted read-only')
    parser.add_argument('--drive', type=float, default=60.0, help='s of driving per condition')
    parser.add_argument('--estop', type=float, default=40.0, help='s of E-stops per condition')
    parser.add_argument('--settle', type=float, default=4.0, help='s before each measurement')
    parser.add_argument('--transport', choices=TRANSPORTS)
    parser.add_argument('--url')
    parser.add_argument('--mode-file')
    parser.add_argument('--log')
    args = parser.parse_args(argv)
    if args.command == 'robot':
        robot(args)
    elif args.command == 'operator' and args.transport == 'dds':
        operator_dds(args)
    elif args.command == 'operator':
        asyncio.run(operator_websocket(args))
    else:
        if args.command == 'run':
            run(args)
        rows = summarize(args.output)
        text = json.dumps({'speed_m_s': SPEED, 'rate_hz': RATE, 'gate_timeout_s': GATE_TIMEOUT,
                           'heartbeat_timeout_s': HEARTBEAT_TIMEOUT, 'rows': rows}, indent=2)
        (args.output / 'summary.json').write_text(text + '\n')
        print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
