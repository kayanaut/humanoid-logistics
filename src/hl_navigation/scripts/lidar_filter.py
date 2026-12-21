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
Give Nav2 the footprint of the robot, and a LiDAR cloud without the robot and its box.

    /lidar/points  ->  /hl/navigation/points     sensor_msgs/PointCloud2, same frame and stamp
    /hl/manipulation/arms  ->  /local_costmap/footprint    geometry_msgs/Polygon

The frame stays that of the LiDAR, so the costmap knows where each ray started. It can then clear
the space along a ray and keep an obstacle that the box hides at the moment.
"""


from geometry_msgs.msg import Point32, Polygon
from hl_common.node_main import run
from hl_navigation import robot_body
import numpy as np
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, qos_profile_sensor_data, QoSProfile,
                       ReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


def rotation_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)]])


class LidarFilter(Node):

    def __init__(self):
        super().__init__('hl_lidar_filter')
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.declare_parameter('enabled', True)      # false: publish no cloud, for fault tests
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(
            PointCloud2, '/hl/navigation/points', qos_profile_sensor_data)
        self.footprint_pub = self.create_publisher(Polygon, '/local_costmap/footprint', 1)
        self.arms = robot_body.HOME
        self.clouds = 0
        self.create_subscription(PointCloud2, '/lidar/points', self._cloud,
                                 qos_profile_sensor_data)
        self.create_subscription(
            String, '/hl/manipulation/arms', self._arms,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))

    def _arms(self, msg):
        if msg.data not in robot_body.ARMS:
            self.get_logger().error(f"unknown state of the arms: '{msg.data}'")
            return
        self.arms = msg.data
        self._publish_footprint()

    def _publish_footprint(self):
        corners = robot_body.FOOTPRINT.get(self.arms)
        if corners:
            self.footprint_pub.publish(Polygon(points=[Point32(x=x, y=y) for x, y in corners]))

    def _cloud(self, cloud):
        if not self.get_parameter('enabled').value:
            return
        try:
            # Use the transform at acquisition time because the base may move between frames.
            transform = self.tf_buffer.lookup_transform(
                self.base_frame, cloud.header.frame_id,
                Time.from_msg(cloud.header.stamp)).transform
        except TransformException as error:
            self.get_logger().warning(f'no transform yet: {error}', throttle_duration_sec=5.0)
            return
        self.clouds += 1
        if self.clouds % 10 == 0:   # Nav2 may start after the last change
            self._publish_footprint()
        points = point_cloud2.read_points_numpy(cloud, ['x', 'y', 'z'])
        points = points[np.isfinite(points).all(axis=1)]    # rays into the open have no return
        offset = transform.translation
        in_base = points @ rotation_matrix(transform.rotation).T + (offset.x, offset.y, offset.z)
        self.publisher.publish(point_cloud2.create_cloud_xyz32(
            cloud.header, points[robot_body.shows_the_hall(in_base, self.arms)]))


if __name__ == '__main__':
    run(LidarFilter)
