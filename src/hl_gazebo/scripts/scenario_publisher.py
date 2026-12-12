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
Publish the scenario record of the running simulation.

/hl/sim/scenario (std_msgs/String, YAML, transient local) carries the scenario.yaml that
hl_gazebo wrote for this run, so skills, perception and experiment scripts read the same table
and shelf heights, slot and box. Simulation only.

Parameter: scenario_file (path).
"""

import pathlib

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class ScenarioPublisher(Node):

    def __init__(self):
        super().__init__('scenario_publisher')
        path = pathlib.Path(self.declare_parameter('scenario_file', '').value)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.scenario_pub = self.create_publisher(String, '/hl/sim/scenario', latched)
        self.scenario_pub.publish(String(data=path.read_text()))
        self.get_logger().info(f'scenario {path}')


def main():
    rclpy.init()
    node = ScenarioPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except (RuntimeError, TypeError) as error:
        # rclpy can wake a subscription after SIGINT has shut down the context.
        if rclpy.ok():
            raise
        node.get_logger().debug(f'ignoring executor shutdown race: {error}')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
