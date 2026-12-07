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
Count the messages received on the given topics for some seconds; print the counts as JSON.

    replay_probe.py --seconds 20 /topic:pkg/msg/Type ...

Latched topics (/tf_static, /robot_description) are subscribed transient-local; all others best
effort, which matches any publisher.
"""

import argparse
import json

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

LATCHED = {'/tf_static', '/robot_description'}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=20.0)
    parser.add_argument('topics', nargs='+')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('replay_probe')
    counts = {}
    for spec in args.topics:
        topic, type_name = spec.split(':', 1)
        counts[topic] = 0
        if topic in LATCHED:
            qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        else:
            qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)

        def callback(_, topic=topic):
            counts[topic] += 1
        node.create_subscription(get_message(type_name), topic, callback, qos, raw=True)
    end = node.get_clock().now().nanoseconds + int(args.seconds * 1e9)
    while rclpy.ok() and node.get_clock().now().nanoseconds < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    print(json.dumps(counts), flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
