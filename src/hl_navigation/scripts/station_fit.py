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
Measure where the truck slot is, from the LiDAR points on the truck walls.

Near the truck, each cloud gives a fit of the walls (outline_fit.py). A good fit publishes the
slot of the scenario as the robot believes it, on /hl/stations. The pose is in the map frame, so
the skills use it like any other goal, but it carries no error of the localization.
"""

import math

from geometry_msgs.msg import Pose
from hl_common.node_main import run
from hl_gazebo import scenario as scenario_lib
from hl_navigation import outline_fit
import numpy as np
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, qos_profile_sensor_data, QoSProfile,
                       ReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3D, Detection3DArray
import yaml

SLOT_ID = 'truck_slot'
NEAR = 2.0          # m from the place station: farther away, the walls are too thin in the cloud


def rotation_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)]])


class StationFit(Node):

    def __init__(self):
        super().__init__('hl_station_fit')
        self.scene = self.declare_parameter('scene', 'p4_warehouse').value
        self.record = None
        self.faces = None
        self.pending = None      # the last cloud: its transforms arrive just after it
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(Detection3DArray, '/hl/stations', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/hl/sim/scenario', self._scenario, latched)
        self.create_subscription(PointCloud2, '/hl/navigation/points', self._cloud,
                                 qos_profile_sensor_data)

    def _scenario(self, msg):
        record = scenario_lib.from_dict(yaml.safe_load(msg.data))
        truck = scenario_lib.load_config(self.scene)[0]['shelf']
        if truck.get('kind') != 'truck':
            self.get_logger().error(f'the scene {self.scene} has no truck to fit')
            return
        self.faces = outline_fit.truck_faces(truck, record.place_station)
        self.record = record

    def _cloud(self, cloud):
        previous, self.pending = self.pending, cloud
        if self.record is None or previous is None:
            return
        stamp = Time.from_msg(previous.header.stamp)
        try:
            sensor = self.tf_buffer.lookup_transform(
                'map', previous.header.frame_id, stamp).transform
            base = self.tf_buffer.lookup_transform('map', 'base_footprint', stamp).transform
        except TransformException as error:
            self.get_logger().warning(f'no transform yet: {error}', throttle_duration_sec=5.0)
            return
        robot = np.array([base.translation.x, base.translation.y])
        if np.linalg.norm(robot - self.record.place_station[:2]) > NEAR:
            return
        points = point_cloud2.read_points_numpy(previous, ['x', 'y', 'z'])
        points = points[np.isfinite(points).all(axis=1)]
        offset = sensor.translation
        points = points @ rotation_matrix(sensor.rotation).T + (offset.x, offset.y, offset.z)
        fit = outline_fit.fit(outline_fit.wall_points(points), robot, self.faces)
        if not fit.good:
            self.get_logger().info(f'no fit of the truck: {fit.reason}',
                                   throttle_duration_sec=2.0)
            return
        self._publish(previous.header.stamp, fit)

    def _publish(self, stamp, fit):
        x, y, z, yaw = self.record.slot_pose
        x, y, yaw = fit.to_believed(x, y, yaw)
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        array = Detection3DArray()
        array.header.stamp = stamp
        array.header.frame_id = 'map'
        detection = Detection3D()
        detection.header = array.header
        detection.id = SLOT_ID
        detection.bbox.center = pose
        array.detections.append(detection)
        self.publisher.publish(array)


if __name__ == '__main__':
    run(StationFit)
