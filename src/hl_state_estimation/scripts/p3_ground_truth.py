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

"""Publish simulation-only floating-base odometry from Gazebo's PosePublisher."""

import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class GroundTruthOdometry(Node):

    def __init__(self):
        super().__init__('p3_ground_truth_odometry')
        self.publish_tf = self.declare_parameter('publish_tf', True).value
        self.publish_pelvis_tf = self.declare_parameter('publish_pelvis_tf', True).value
        output_topic = self.declare_parameter('output_topic', '/odom').value
        self.previous = None
        self.broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, output_topic, 10)
        self.create_subscription(TFMessage, '/hl/sim/ground_truth/robot_pose',
                                 self.on_pose, 10)

    def on_pose(self, message):
        pose = next((item for item in message.transforms if item.child_frame_id == 'g1'), None)
        if pose is None:
            return
        stamp = pose.header.stamp
        seconds = stamp.sec + stamp.nanosec * 1.0e-9
        q = pose.transform.rotation
        yaw = yaw_of(q)
        yaw_half = yaw * 0.5
        yaw_q = (0.0, 0.0, math.sin(yaw_half), math.cos(yaw_half))
        # base_footprint follows x, y and yaw. Keep pelvis roll and pitch in its child TF.
        relative_q = (
            yaw_q[3] * q.x + yaw_q[2] * q.y,
            yaw_q[3] * q.y - yaw_q[2] * q.x,
            yaw_q[3] * q.z - yaw_q[2] * q.w,
            yaw_q[3] * q.w + yaw_q[2] * q.z,
        )

        base_transform = TransformStamped()
        base_transform.header.stamp = stamp
        base_transform.header.frame_id = 'odom'
        base_transform.child_frame_id = 'base_footprint'
        base_transform.transform.translation.x = pose.transform.translation.x
        base_transform.transform.translation.y = pose.transform.translation.y
        base_transform.transform.rotation.z = yaw_q[2]
        base_transform.transform.rotation.w = yaw_q[3]

        pelvis_transform = TransformStamped()
        pelvis_transform.header.stamp = stamp
        pelvis_transform.header.frame_id = 'base_footprint'
        pelvis_transform.child_frame_id = 'pelvis'
        pelvis_transform.transform.translation.z = pose.transform.translation.z
        pelvis_transform.transform.rotation.x = relative_q[0]
        pelvis_transform.transform.rotation.y = relative_q[1]
        pelvis_transform.transform.rotation.z = relative_q[2]
        pelvis_transform.transform.rotation.w = relative_q[3]
        transforms = []
        if self.publish_tf:
            transforms.append(base_transform)
        if self.publish_pelvis_tf:
            transforms.append(pelvis_transform)
        if transforms:
            self.broadcaster.sendTransform(transforms)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = pose.transform.translation.x
        odom.pose.pose.position.y = pose.transform.translation.y
        odom.pose.pose.position.z = pose.transform.translation.z
        odom.pose.pose.orientation = base_transform.transform.rotation
        if self.previous is not None:
            old_time, old_x, old_y, old_yaw = self.previous
            dt = seconds - old_time
            if dt > 1e-6:
                world_x = (pose.transform.translation.x - old_x) / dt
                world_y = (pose.transform.translation.y - old_y) / dt
                cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
                odom.twist.twist.linear.x = cos_yaw * world_x + sin_yaw * world_y
                odom.twist.twist.linear.y = -sin_yaw * world_x + cos_yaw * world_y
                odom.twist.twist.angular.z = wrap(yaw - old_yaw) / dt
        self.previous = (seconds, pose.transform.translation.x, pose.transform.translation.y, yaw)
        self.odom_pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = GroundTruthOdometry()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
