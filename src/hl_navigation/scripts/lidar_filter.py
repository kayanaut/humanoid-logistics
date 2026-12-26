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
                   ->  /hl/navigation/scan       sensor_msgs/LaserScan in base_footprint, for AMCL
    /hl/manipulation/arms  ->  /local_costmap/footprint    geometry_msgs/Polygon

The frame stays that of the LiDAR, so the costmap knows where each ray started. It can then clear
the space along a ray and keep an obstacle that the box hides at the moment. The scan, published
only with scan_enabled, holds the nearest return per bearing between the floor and the wall tops.
"""


from geometry_msgs.msg import Point32, Polygon
from hl_common.node_main import run
from hl_navigation import planar_scan, robot_body
import numpy as np
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, qos_profile_sensor_data, QoSProfile,
                       ReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, ExtrapolationException, TransformException, TransformListener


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
        # How far the newest transform may trail the cloud. In P3 the pelvis transform follows
        # each 4 ms IMU sample and often arrives just after the cloud: exact lookups dropped
        # 68 % of the clouds and stopped the collision monitor 26 times in one route.
        self.max_transform_lag = self.declare_parameter('max_transform_lag_s', 0.02).value
        self.scan_enabled = self.declare_parameter('scan_enabled', False).value
        self.scan_beams = self.declare_parameter('scan_beams', 360).value
        # Above the floor, also when the fixed pelvis height of the P3 TF is 0.10 m off, and
        # below the 2.5 m walls of the P3 hall.
        self.scan_min_height = self.declare_parameter('scan_min_height', 0.30).value
        self.scan_max_height = self.declare_parameter('scan_max_height', 2.40).value
        self.scan_range_min = self.declare_parameter('scan_range_min', 0.30).value
        self.scan_range_max = self.declare_parameter('scan_range_max', 30.0).value
        self.scan_pub = self.create_publisher(
            LaserScan, '/hl/navigation/scan', qos_profile_sensor_data)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(
            PointCloud2, '/hl/navigation/points', qos_profile_sensor_data)
        self.footprint_pub = self.create_publisher(Polygon, '/local_costmap/footprint', 1)
        self.walking = self.declare_parameter('walking', False).value    # tucks a held box in
        # The arms at the start; hl_manipulation reports every later change.
        self.arms = self.declare_parameter('arms', robot_body.HOME).value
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
        corners = robot_body.footprint(self.arms, self.walking)
        if corners:
            self.footprint_pub.publish(Polygon(points=[Point32(x=x, y=y) for x, y in corners]))

    def _cloud(self, cloud):
        if not self.get_parameter('enabled').value:
            return
        stamp = Time.from_msg(cloud.header.stamp)
        try:
            # Use the transform at acquisition time because the base may move between frames.
            transform = self.tf_buffer.lookup_transform(
                self.base_frame, cloud.header.frame_id, stamp).transform
        except ExtrapolationException as error:
            transform = self._recent_transform(cloud.header.frame_id, stamp, error)
        except TransformException as error:
            transform = None
            self.get_logger().warning(f'no transform yet: {error}', throttle_duration_sec=5.0)
        if transform is None:
            return
        self.clouds += 1
        if self.clouds % 10 == 0:   # Nav2 may start after the last change
            self._publish_footprint()
        points = point_cloud2.read_points_numpy(cloud, ['x', 'y', 'z'])
        points = points[np.isfinite(points).all(axis=1)]    # rays into the open have no return
        offset = transform.translation
        in_base = points @ rotation_matrix(transform.rotation).T + (offset.x, offset.y, offset.z)
        hall = robot_body.shows_the_hall(in_base, self.arms)
        self.publisher.publish(point_cloud2.create_cloud_xyz32(cloud.header, points[hall]))
        if self.scan_enabled:
            self._publish_scan(cloud.header.stamp, in_base[hall])

    def _publish_scan(self, stamp, in_base):
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = self.base_frame
        scan.angle_min, scan.angle_increment = planar_scan.beam_angles(self.scan_beams)
        scan.angle_max = scan.angle_min + (self.scan_beams - 1) * scan.angle_increment
        scan.range_min = self.scan_range_min
        scan.range_max = self.scan_range_max
        scan.ranges = planar_scan.ranges(
            in_base, self.scan_beams, self.scan_min_height, self.scan_max_height,
            self.scan_range_min, self.scan_range_max).tolist()
        self.scan_pub.publish(scan)

    def _recent_transform(self, frame, stamp, error):
        """Return the newest transform if it trails the cloud by little, else None."""
        try:
            latest = self.tf_buffer.lookup_transform(self.base_frame, frame, Time())
        except TransformException as latest_error:
            self.get_logger().warning(f'no transform yet: {latest_error}',
                                      throttle_duration_sec=5.0)
            return None
        lag = (stamp - Time.from_msg(latest.header.stamp)).nanoseconds * 1e-9
        if 0.0 <= lag <= self.max_transform_lag:
            return latest.transform
        self.get_logger().warning(f'no transform yet: {error}', throttle_duration_sec=5.0)
        return None


if __name__ == '__main__':
    run(LidarFilter)
