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
Park a walking robot from a series of start offsets, and score each stop against ground truth.

Start the walking simulation with state_estimator:=ground_truth, and locomotion_server.py with
walking:=true and clearance_check:=false. Each case places a parking pose relative to where the
robot stands, calls /hl/approach_object, then retreats 0.5 m before the next case.

    ros2 run hl_experiments p4_approach_trials.py --output build/approach.json --ros-args \
        -p use_sim_time:=true
"""

import argparse
import json
import math
import pathlib
import time

from geometry_msgs.msg import PoseStamped
from hl_locomotion_skills.motion_laws import ahead_of, in_frame, Window
from hl_msgs.action import ApproachObject, Retreat
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String

STANDOFF = 0.30            # m, the pick standoff
RETREAT = 0.5              # m, as the delivery tree leaves the table
# (ahead [m], left [m], turn [deg]) of the parking pose, seen from the robot.
CASES = [(0.50, 0.00, 0), (0.30, 0.10, 0), (0.30, -0.10, 5), (0.10, 0.05, -10),
         (-0.10, 0.00, 0), (0.60, 0.15, 10), (0.05, -0.15, 0), (0.40, 0.00, 15),
         (0.20, -0.05, -15), (0.00, 0.00, 10)]


class Trials(Node):

    def __init__(self):
        super().__init__('p4_approach_trials')
        self.pose = self.support = None
        self.policy_runs = False
        self.stamp, self.lowest = 0.0, math.inf
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Odometry, '/odom', self._odometry, 10)
        self.create_subscription(String, '/hl/p3/support_state',
                                 lambda msg: setattr(self, 'support', msg.data), 10)
        self.create_subscription(JointState, '/hl/policy/joint_targets',
                                 lambda _: setattr(self, 'policy_runs', True), 10)
        self.release = self.create_publisher(Empty, '/hl/p3/release_support', 1)
        self.arms = self.create_publisher(String, '/hl/manipulation/arms', latched)
        self.approach = ActionClient(self, ApproachObject, '/hl/approach_object')
        self.retreat = ActionClient(self, Retreat, '/hl/retreat')

    def _odometry(self, msg):
        point, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (point.x, point.y, yaw)
        self.stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.support == 'detached':
            self.lowest = min(self.lowest, point.z)

    def until(self, condition, what, timeout=300.0):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > deadline:
                raise RuntimeError(f'timed out waiting for {what}')
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait(self, seconds):
        start = self.stamp
        self.until(lambda: self.stamp - start >= seconds, f'{seconds} s of simulation')

    def call(self, client, goal):
        sent = client.send_goal_async(goal)
        self.until(sent.done, 'the goal response')
        handle = sent.result()
        if not handle.accepted:
            raise RuntimeError('goal rejected')
        result = handle.get_result_async()
        self.until(result.done, 'the result')
        return result.result().result

    def error(self, parking):
        """Return (past, left, turn) of the robot in the frame of the parking pose."""
        return in_frame(parking, self.pose)

    def run_case(self, case):
        ahead, left, turn = case
        x, y, yaw = self.pose
        parking = (x + ahead * math.cos(yaw) - left * math.sin(yaw),
                   y + ahead * math.sin(yaw) + left * math.cos(yaw), yaw + math.radians(turn))
        target = ahead_of(parking, STANDOFF)[:2]
        goal = ApproachObject.Goal(heading=parking[2], standoff=STANDOFF,
                                   target_pose=PoseStamped())
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.pose.position.x, goal.target_pose.pose.position.y = target
        started = self.stamp
        result = self.call(self.approach, goal)
        seconds = self.stamp - started
        at_result = self.error(parking)
        self.wait(5.0)
        later = self.error(parking)
        window = Window()
        inside = (-window.short <= later[0] <= window.past and abs(later[1]) <= window.side
                  and abs(later[2]) <= window.heading)
        before = self.pose
        retreat = self.call(self.retreat, Retreat.Goal(distance=RETREAT))
        self.wait(2.0)
        walked = -in_frame(before, self.pose)[0]
        return {'ahead_m': ahead, 'left_m': left, 'turn_deg': turn, 'success': result.success,
                'failure': result.failure_reason, 'sim_s': round(seconds, 1),
                'at_result': [round(at_result[0], 4), round(at_result[1], 4),
                              round(math.degrees(at_result[2]), 2)],
                'after_5s': [round(later[0], 4), round(later[1], 4),
                             round(math.degrees(later[2]), 2)],
                'inside_window': inside, 'retreat_ok': retreat.success,
                'retreat_walked_m': round(walked, 3)}


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--output', type=pathlib.Path, required=True)
    parser.add_argument('--holding', action='store_true',
                        help='report a held box, so that the velocity gate applies its limits')
    parser.add_argument('--cases', type=int, default=len(CASES))
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init()
    node = Trials()
    # Release only a robot that its policy already holds up, or it falls.
    node.until(lambda: node.pose and node.support == 'attached' and node.policy_runs,
               'the walking policy, with the robot on its support')
    if args.holding:
        node.arms.publish(String(data='holding'))
    node.wait(5.0)
    node.release.publish(Empty())
    node.until(lambda: node.support == 'detached', 'the release', timeout=60.0)
    node.wait(3.0)
    node.until(lambda: node.approach.server_is_ready() and node.retreat.server_is_ready(),
               'the skills', timeout=120.0)
    report = {'holding': args.holding, 'cases': []}
    for case in CASES[:args.cases]:
        row = node.run_case(case)
        report['cases'].append(row)
        print('P4_APPROACH ' + json.dumps(row), flush=True)
        report['lowest_pelvis_m'] = round(node.lowest, 3)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2) + '\n')
        if node.lowest < 0.55:
            print('P4_APPROACH_FALL', flush=True)
            break
    inside = sum(row['inside_window'] for row in report['cases'])
    print(f"P4_APPROACH_DONE {inside}/{len(report['cases'])} inside the window, "
          f'lowest pelvis {node.lowest:.3f} m', flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
