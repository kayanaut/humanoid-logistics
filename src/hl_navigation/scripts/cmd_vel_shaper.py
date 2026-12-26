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

"""Raise small P3 Nav2 commands to the measured walking envelope before collision monitoring."""

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node


def shape(vx, vy, wz, minimum_linear_x, minimum_linear_y, minimum_angular_z, input_deadband,
          lateral_deadband):
    """
    Return the command (vx, vy [m/s], wz [rad/s]) with the values that the policy can act on.

    Sideways is raised only when nothing else moves the robot: a lone correction inside the dead
    zone would leave it standing beside its goal, while walking and turning keep their own.
    From a standstill the policy did not step at 0.15 m/s or less, and reached 0.08-0.11 m/s
    at 0.2 m/s (p3_profiles.SIDEWAYS_STEP).
    """
    vx = signed_minimum(vx, minimum_linear_x, input_deadband)
    wz = signed_minimum(wz, minimum_angular_z, input_deadband)
    if vx == 0.0 and wz == 0.0:
        vy = signed_minimum(vy, minimum_linear_y, lateral_deadband)
    return vx, vy, wz


def signed_minimum(value, minimum, input_deadband):
    if minimum <= 0.0 or value == 0.0:
        return value
    if input_deadband > 0.0 and abs(value) < input_deadband:
        return 0.0
    if abs(value) >= minimum:
        return value
    return minimum if value > 0.0 else -minimum


class CommandShaper(Node):

    def __init__(self):
        super().__init__('p3_cmd_vel_shaper')
        self.minimum_linear_x = self.declare_parameter('minimum_linear_x', 0.2).value
        self.minimum_linear_y = self.declare_parameter('minimum_linear_y', 0.2).value
        self.minimum_angular_z = self.declare_parameter('minimum_angular_z', 0.2).value
        self.input_deadband = self.declare_parameter('input_deadband', 0.05).value
        self.lateral_deadband = self.declare_parameter('lateral_deadband', 0.02).value
        self.publisher = self.create_publisher(TwistStamped,
                                               '/hl/navigation/cmd_vel_shaped', 1)
        self.create_subscription(TwistStamped, '/hl/navigation/cmd_vel_raw', self.on_command, 1)

    def on_command(self, command):
        twist = command.twist
        twist.linear.x, twist.linear.y, twist.angular.z = shape(
            twist.linear.x, twist.linear.y, twist.angular.z, self.minimum_linear_x,
            self.minimum_linear_y, self.minimum_angular_z, self.input_deadband,
            self.lateral_deadband)
        self.publisher.publish(command)


def main(args=None):
    rclpy.init(args=args)
    node = CommandShaper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
