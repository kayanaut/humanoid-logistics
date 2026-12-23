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

"""Estimate planar base velocity from the lowest, slow-moving G1 foot."""

# The node computes both foot positions from /joint_states with the kinematics of
# /robot_description. It does not look the feet up in TF: those lookups raced
# robot_state_publisher, dropped most samples and left gaps of up to 2.9 s.
# By default it uses every second message: 125 Hz of the 250 Hz joint stream, the
# rate that the offline EKF replay of seeds 42-44 validated.

import math

from hl_state_estimation.leg_kinematics import (
    chain_position, parse_chain, planar_twist_covariance, stance_velocity, world_to_body_xy)
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String

SIDES = ('left', 'right')


class LegOdometry(Node):

    def __init__(self):
        super().__init__('p3_leg_odometry')
        self.declare_parameter('stance_height_difference_m', 0.035)
        self.declare_parameter('max_foot_vertical_speed_m_s', 0.18)
        self.declare_parameter('joint_sample_stride', 2)
        self.joint_messages = 0
        self.chains = None
        self.previous_stamp_ns = None
        self.previous_feet = {}
        self.orientation = None
        self.angular_velocity = (0.0, 0.0, 0.0)
        self.publisher = self.create_publisher(Odometry, '/hl/leg_odometry', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/robot_description', self.on_description, latched)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 50)
        self.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)

    def on_description(self, message):
        try:
            self.chains = {side: parse_chain(message.data, f'{side}_ankle_roll_link')
                           for side in SIDES}
        except (ValueError, SyntaxError) as error:
            self.get_logger().error(f'cannot build the leg chains: {error}')

    def on_imu(self, message):
        q = message.orientation
        if all(math.isfinite(value) for value in (q.x, q.y, q.z, q.w)):
            self.orientation = (q.x, q.y, q.z, q.w)
        angular = message.angular_velocity
        self.angular_velocity = (angular.x, angular.y, angular.z)

    def on_joints(self, message):
        if self.chains is None or self.orientation is None:
            return
        self.joint_messages += 1
        stride = max(1, self.get_parameter('joint_sample_stride').value)
        if (self.joint_messages - 1) % stride:
            return
        stamp_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if self.previous_stamp_ns is not None and stamp_ns <= self.previous_stamp_ns:
            return
        positions = dict(zip(message.name, message.position))
        try:
            feet = {side: chain_position(self.chains[side], positions) for side in SIDES}
        except KeyError:
            return

        current_time = stamp_ns * 1.0e-9
        velocities = {}
        for side, point in feet.items():
            if side in self.previous_feet:
                previous_time, previous_point = self.previous_feet[side]
                velocity = stance_velocity(previous_point, point,
                                           current_time - previous_time,
                                           self.angular_velocity)
                if velocity is not None:
                    velocities[side] = velocity

        self.previous_feet = {side: (current_time, point) for side, point in feet.items()}
        self.previous_stamp_ns = stamp_ns
        if not velocities:
            return

        lowest = min(point[2] for point in feet.values())
        height_difference = self.get_parameter('stance_height_difference_m').value
        max_vertical_speed = self.get_parameter('max_foot_vertical_speed_m_s').value
        candidates = [
            side for side, point in feet.items()
            if side in velocities and point[2] <= lowest + height_difference
            and abs(velocities[side][2]) <= max_vertical_speed
        ]
        if not candidates:
            return

        samples = [world_to_body_xy(velocities[side], self.orientation) for side in candidates]
        vx = sum(sample[0] for sample in samples) / len(samples)
        vy = sum(sample[1] for sample in samples) / len(samples)
        if not math.isfinite(vx) or not math.isfinite(vy):
            return

        odometry = Odometry()
        odometry.header.stamp = message.header.stamp
        odometry.header.frame_id = 'odom'
        odometry.child_frame_id = 'base_footprint'
        odometry.twist.twist.linear.x = vx
        odometry.twist.twist.linear.y = vy
        odometry.twist.covariance = planar_twist_covariance()
        self.publisher.publish(odometry)


def main(args=None):
    rclpy.init(args=args)
    node = LegOdometry()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
