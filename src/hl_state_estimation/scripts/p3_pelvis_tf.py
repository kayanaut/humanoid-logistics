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

"""Publish the pelvis attitude from IMU data without simulator ground truth."""

import math

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster


class PelvisTransform(Node):

    def __init__(self):
        super().__init__('p3_pelvis_transform')
        self.pelvis_height = self.declare_parameter('pelvis_height', 0.7892).value
        self.imu_orientation = None
        self.imu_stamp = None
        self.broadcaster = TransformBroadcaster(self)
        self.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)

    def on_imu(self, message):
        q = message.orientation
        norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        if not math.isfinite(norm) or norm < 0.5:
            return
        self.imu_orientation = (q.x / norm, q.y / norm, q.z / norm, q.w / norm)
        self.imu_stamp = message.header.stamp
        self.publish_transform()

    def publish_transform(self):
        if self.imu_orientation is None:
            return
        x, y, z, w = self.imu_orientation
        imu_yaw = math.atan2(2.0 * (w * z + x * y),
                             1.0 - 2.0 * (y * y + z * z))
        half = imu_yaw * 0.5
        yaw_sin, yaw_cos = math.sin(half), math.cos(half)
        # Strip the IMU's world yaw to publish pelvis roll and pitch only.
        # Using /odom here would feed the EKF yaw back into its own IMU measurement.
        relative = (yaw_cos * x + yaw_sin * y,
                    yaw_cos * y - yaw_sin * x,
                    yaw_cos * z - yaw_sin * w,
                    yaw_cos * w + yaw_sin * z)
        transform = TransformStamped()
        transform.header.stamp = self.imu_stamp
        transform.header.frame_id = 'base_footprint'
        transform.child_frame_id = 'pelvis'
        transform.transform.translation.z = self.pelvis_height
        transform.transform.rotation.x = relative[0]
        transform.transform.rotation.y = relative[1]
        transform.transform.rotation.z = relative[2]
        transform.transform.rotation.w = relative[3]
        self.broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = PelvisTransform()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
