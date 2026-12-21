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
Odometry of locomotion mode L1 'planar': /odom and the TF odom -> base_footprint.

The measured positions and velocities of the virtual base joints come from the
base_state_broadcaster, so the odometry is exact. The odom frame is the simulation's world
origin. P3 replaces this node by an estimator over the IMU and the leg kinematics (WP3.6).
"""

import math

from geometry_msgs.msg import TransformStamped
from hl_common.node_main import run
from hl_state_estimation.planar import base_state
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

JOINTS = ('base_x_joint', 'base_y_joint', 'base_yaw_joint')


class PlanarOdometry(Node):

    def __init__(self):
        super().__init__('hl_planar_odometry')
        self.declare_parameter('enabled', True)      # false: publish nothing, for fault tests
        self.odometry = self.create_publisher(Odometry, '/odom', 10)
        self.broadcaster = TransformBroadcaster(self)
        self.create_subscription(
            JointState, '/base_state_broadcaster/joint_states', self._joints, 10)

    def _joints(self, msg):
        index = {name: i for i, name in enumerate(msg.name)}
        if any(name not in index for name in JOINTS) or not self.get_parameter('enabled').value:
            return
        pose, velocity = base_state([msg.position[index[name]] for name in JOINTS],
                                    [msg.velocity[index[name]] for name in JOINTS])
        if not all(map(math.isfinite, (*pose, *velocity))):
            return
        transform = TransformStamped()
        transform.header.stamp = msg.header.stamp
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_footprint'
        transform.transform.translation.x = pose[0]
        transform.transform.translation.y = pose[1]
        transform.transform.rotation.z = math.sin(pose[2] / 2.0)
        transform.transform.rotation.w = math.cos(pose[2] / 2.0)
        self.broadcaster.sendTransform(transform)

        odometry = Odometry(header=transform.header, child_frame_id='base_footprint')
        odometry.pose.pose.position.x = pose[0]
        odometry.pose.pose.position.y = pose[1]
        odometry.pose.pose.orientation = transform.transform.rotation
        odometry.twist.twist.linear.x = velocity[0]
        odometry.twist.twist.linear.y = velocity[1]
        odometry.twist.twist.angular.z = velocity[2]
        self.odometry.publish(odometry)


if __name__ == '__main__':
    run(PlanarOdometry)
