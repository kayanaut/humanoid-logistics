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
Walk, zero the velocity command, and record how far the robot still travels.

Start the walking simulation with state_estimator:=ground_truth, for example p3.launch.py with
posture:=carry_close payload_mass:=1.0 payload_hands:=right. The commands enter the velocity gate
as those of a skill, so a stop takes its real way. The motions come in a seeded random order.

    ros2 run hl_experiments p4_stop_trials.py --output build/stops.json --ros-args \
        -p use_sim_time:=true
"""

import argparse
import json
import math
import pathlib
import random
import statistics
import time

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String

# (forward [m/s], left [m/s], turn [rad/s]), as Nav2 and the skills command them.
MOTIONS = {'straight': (0.2, 0.0, 0.0), 'fast': (0.3, 0.0, 0.0), 'left arc': (0.2, 0.0, 0.2),
           'right arc': (0.2, 0.0, -0.2), 'back': (-0.2, 0.0, 0.0),
           'left arrival': (0.2, 0.0, 0.2), 'right arrival': (0.2, 0.0, -0.2)}
# As Nav2 ends a walk: the forward speed goes to zero first, and the robot still turns for a while.
# The overrun of delivery seed 4 followed such a turn.
ARRIVALS = {'left arrival': (0.0, 0.0, 0.2), 'right arrival': (0.0, 0.0, -0.2)}
ARRIVAL_TURN = 0.7         # s
WATCH = 7.0                # s after the stop
OVERRUN = 0.15             # m, the coast that the approach plans for at most
PERIOD = 0.02              # s between two commands
FALLEN = 0.55              # m, height of the pelvis


class Stops(Node):

    def __init__(self):
        super().__init__('p4_stop_trials')
        self.pose = self.support = None
        self.policy_runs = False
        self.stamp, self.lowest = 0.0, math.inf
        self.trace = None
        self.sent = 0.0
        self.velocity = None
        self.pushes = 0              # of the stop brake in the velocity gate
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Odometry, '/odom', self._odometry, 10)
        self.create_subscription(String, '/hl/p3/support_state',
                                 lambda msg: setattr(self, 'support', msg.data), 10)
        self.create_subscription(JointState, '/hl/policy/joint_targets',
                                 lambda _: setattr(self, 'policy_runs', True), 10)
        self.create_subscription(String, '/hl/cmd_vel_source', self._on_source, latched)
        self.release = self.create_publisher(Empty, '/hl/p3/release_support', 1)
        self.arms = self.create_publisher(String, '/hl/manipulation/arms', latched)
        self.command = self.create_publisher(TwistStamped, '/hl/cmd_vel_skill', 1)

    def _on_source(self, msg):
        self.pushes += msg.data == 'brake'

    def _odometry(self, msg):
        point, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (point.x, point.y, yaw)
        self.stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.support == 'detached':
            self.lowest = min(self.lowest, point.z)
        if self.velocity is not None and self.stamp - self.sent >= PERIOD:
            self.sent = self.stamp
            self._send(msg.header.stamp, self.velocity)
        if self.trace is not None and (
                not self.trace or self.stamp - self.trace[-1][0] >= 0.05):
            self.trace.append((self.stamp, *self.pose))

    def _send(self, stamp, velocity):
        command = TwistStamped()
        command.header.stamp = stamp
        command.header.frame_id = 'base_footprint'
        command.twist.linear.x, command.twist.linear.y, command.twist.angular.z = velocity
        self.command.publish(command)

    def until(self, condition, what, timeout=300.0):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > deadline:
                raise RuntimeError(f'timed out waiting for {what}')
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait(self, seconds):
        start = self.stamp
        self.until(lambda: self.stamp - start >= seconds, f'{seconds} s of simulation')

    def stop_after(self, name, seconds):
        """Walk for `seconds`, stop, and return the travel after the stop."""
        self.velocity = MOTIONS[name]
        self.wait(seconds)
        if name in ARRIVALS:
            self.velocity = ARRIVALS[name]
            self.wait(ARRIVAL_TURN)
        self.velocity = (0.0, 0.0, 0.0)
        self.pushes = 0
        x, y, yaw = self.pose
        self.trace = []
        self.wait(WATCH)
        trace, self.trace, self.velocity = self.trace, None, None
        start = trace[0][0]
        travel = [(t - start, math.hypot(px - x, py - y)) for t, px, py, _ in trace]
        final = travel[-1][1]
        moving = [t for t, distance in travel if abs(distance - final) > 0.02]
        turn = math.remainder(trace[-1][3] - yaw, 2 * math.pi)
        return {'motion': name, 'walked_s': round(seconds, 2), 'travel_m': round(final, 3),
                'farthest_m': round(max(distance for _, distance in travel), 3),
                'settled_s': round(moving[-1] if moving else 0.0, 2),
                'turned_deg': round(math.degrees(turn), 1),
                'pushes': self.pushes,
                'travel_by_second_m': [round(next(d for t, d in travel if t >= second - 0.06), 3)
                                       for second in range(1, int(WATCH) + 1)]}


def summary(stops):
    """Return the figures of a list of stops, over all of them and per motion."""
    def figures(rows):
        travel = sorted(row['farthest_m'] for row in rows)
        return {'stops': len(travel), 'median_m': round(statistics.median(travel), 3),
                'max_m': travel[-1], 'overruns': sum(value > OVERRUN for value in travel),
                'pushed': sum(row['pushes'] > 0 for row in rows)}
    return {'all': figures(stops), **{
        name: figures(rows) for name in MOTIONS
        if (rows := [row for row in stops if row['motion'] == name])}}


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--output', type=pathlib.Path, required=True)
    parser.add_argument('--holding', action='store_true',
                        help='report a held box, so that the velocity gate applies its limits')
    parser.add_argument('--motions', nargs='+', choices=MOTIONS, default=list(MOTIONS))
    parser.add_argument('--repeats', type=int, default=8, help='stops per motion')
    parser.add_argument('--seed', type=int, default=0)
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init()
    node = Stops()
    # Release only a robot that its policy already holds up, or it falls.
    node.until(lambda: node.pose and node.support == 'attached' and node.policy_runs,
               'the walking policy, with the robot on its support')
    if args.holding:
        node.arms.publish(String(data='holding'))
    node.wait(5.0)
    node.release.publish(Empty())
    node.until(lambda: node.support == 'detached', 'the release', timeout=60.0)
    node.wait(3.0)
    rng = random.Random(args.seed)
    plan = [name for name in args.motions for _ in range(args.repeats)]
    rng.shuffle(plan)
    report = {'holding': args.holding, 'seed': args.seed, 'watch_s': WATCH, 'stops': []}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    for name in plan:
        # The step phase at the stop is random, as in a mission.
        row = node.stop_after(name, rng.uniform(2.5, 3.5))
        report['stops'].append(row)
        report['summary'] = summary(report['stops'])
        report['lowest_pelvis_m'] = round(node.lowest, 3)
        args.output.write_text(json.dumps(report, indent=2) + '\n')
        print('P4_STOP ' + json.dumps(row), flush=True)
        if node.lowest < FALLEN:
            print('P4_STOP_FALL', flush=True)
            break
    print('P4_STOP_DONE ' + json.dumps(report['summary']) +
          f' lowest pelvis {node.lowest:.3f} m', flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
