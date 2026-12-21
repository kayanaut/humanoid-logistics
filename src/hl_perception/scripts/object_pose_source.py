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

"""Publish the box pose from simulator truth or ArUco fiducials plus RGB-D."""

from collections import deque
import math

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose
from hl_common.node_main import run
from hl_gazebo import scenario as scenario_lib
from hl_perception import markers
import numpy as np
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, qos_profile_sensor_data, QoSProfile,
                       ReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float64MultiArray, Header, String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
import yaml

TF_WAIT = 1.0  # s of image time that a detection waits for the camera pose


def _quat_rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def _rotation_quat(rotation):
    matrix = np.asarray(rotation, float)
    trace = float(np.trace(matrix))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        result = [(matrix[2, 1] - matrix[1, 2]) / scale,
                  (matrix[0, 2] - matrix[2, 0]) / scale,
                  (matrix[1, 0] - matrix[0, 1]) / scale, 0.25 * scale]
    else:
        axis = int(np.argmax(np.diag(matrix)))
        if axis == 0:
            scale = math.sqrt(1 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) * 2
            result = [0.25 * scale, (matrix[0, 1] + matrix[1, 0]) / scale,
                      (matrix[0, 2] + matrix[2, 0]) / scale,
                      (matrix[2, 1] - matrix[1, 2]) / scale]
        elif axis == 1:
            scale = math.sqrt(1 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]) * 2
            result = [(matrix[0, 1] + matrix[1, 0]) / scale, 0.25 * scale,
                      (matrix[1, 2] + matrix[2, 1]) / scale,
                      (matrix[0, 2] - matrix[2, 0]) / scale]
        else:
            scale = math.sqrt(1 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) * 2
            result = [(matrix[0, 2] + matrix[2, 0]) / scale,
                      (matrix[1, 2] + matrix[2, 1]) / scale, 0.25 * scale,
                      (matrix[1, 0] - matrix[0, 1]) / scale]
    return np.asarray(result, float) / np.linalg.norm(result)


def _pose_msg(translation, rotation):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, translation)
    q = _rotation_quat(rotation)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, q)
    return pose


class ObjectPoseSource(Node):

    def __init__(self):
        super().__init__('hl_object_pose_source')
        self.declare_parameter('source', 'sim_ground_truth')
        self.declare_parameter('world_frame', 'map')
        self.declare_parameter('marker_size', 0.10)
        self.declare_parameter('enabled', True)      # false: publish nothing, for fault tests
        self.declare_parameter('image_topic', '/head_camera/color/image_raw')
        self.declare_parameter('depth_topic', '/head_camera/depth/image_raw')
        self.declare_parameter('camera_info_topic', '/head_camera/color/camera_info')
        self.source = str(self.get_parameter('source').value)
        self.world_frame = str(self.get_parameter('world_frame').value)
        self.marker_size = float(self.get_parameter('marker_size').value)
        if self.source not in ('sim_ground_truth', 'fiducial'):
            raise ValueError('source must be sim_ground_truth or fiducial')
        self.bridge = CvBridge()
        self.camera_info = None
        self.frames = {}  # image stamp [ns] -> {'image': message, 'depth': array}
        self.record = None
        self.latest_ground_truth = None
        self.pending = deque()  # (image header, box poses in the camera frame)
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        cv2.setNumThreads(1)
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.publisher = self.create_publisher(Detection3DArray, '/hl/objects', 10)
        self.error_publisher = self.create_publisher(
            Float64MultiArray, '/hl/perception/pose_error', 10)
        # The stamp of every processed image: also without a box in view, the detector works.
        self.alive_publisher = self.create_publisher(
            Header, '/hl/perception/alive', qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/hl/sim/ground_truth/poses', self._ground_truth, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/hl/sim/scenario', self._scenario, latched)
        self.create_subscription(CameraInfo, str(self.get_parameter('camera_info_topic').value),
                                 self._camera_info, qos_profile_sensor_data)
        self.create_subscription(Image, str(self.get_parameter('depth_topic').value),
                                 lambda msg: self._add(msg, 'depth'), qos_profile_sensor_data)
        self.create_subscription(Image, str(self.get_parameter('image_topic').value),
                                 lambda msg: self._add(msg, 'colour'), qos_profile_sensor_data)
        self.get_logger().info(f'object source={self.source}, publishing /hl/objects')

    def _scenario(self, msg):
        self.record = scenario_lib.from_dict(yaml.safe_load(msg.data))

    def _camera_info(self, msg):
        self.camera_info = msg

    def _add(self, msg, key):
        """Collect the colour and the depth image of one moment; detect once both are there."""
        if (self.source != 'fiducial' or self.record is None or self.camera_info is None or
                not self.get_parameter('enabled').value):
            return
        try:
            array = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as error:  # noqa: BLE001
            self.get_logger().warning(f'{key} conversion failed: {error}')
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        self.frames.setdefault(stamp, {})[key] = (msg, array)
        frame = self.frames[stamp]
        if len(frame) == 2:
            self.frames = {s: f for s, f in self.frames.items() if s > stamp}
            self._detect(*frame['colour'], frame['depth'][1])
        elif len(self.frames) > 5:
            del self.frames[min(self.frames)]

    def _ground_truth(self, msg):
        if self.record is None or not self.get_parameter('enabled').value:
            return
        for transform in msg.transforms:
            if transform.child_frame_id != self.record.box.name:
                continue
            t = transform.transform
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = (
                t.translation.x, t.translation.y, t.translation.z)
            pose.orientation = t.rotation
            self.latest_ground_truth = pose
            if self.source == 'sim_ground_truth':
                self._publish(pose, self.record.box.size, transform.header.stamp)

    def _detect(self, msg, frame, depth):
        if frame.ndim == 2:
            gray = frame
        elif msg.encoding.lower().startswith('rgb'):
            gray = cv2.cvtColor(frame, cv2.COLOR_RGB2GRAY)
        else:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        info = self.camera_info
        candidates = markers.estimates(
            gray, self.dictionary, self.marker_size, np.array(info.k, float).reshape(3, 3),
            np.asarray(info.d, float), depth, self.record.box.markers,
            self.record.box.size)
        self.alive_publisher.publish(msg.header)
        if candidates:
            self.pending.append((msg.header, info.header.frame_id, candidates))
        self._locate(Time.from_msg(msg.header.stamp))

    def _locate(self, now):
        """
        Publish the detections whose camera pose at the time of the image is known.

        Gazebo stamps an image when it renders it, a few frames ahead of the TF stream. While the
        robot walks, the latest camera pose would be wrong by centimetres, so a detection waits
        for the pose of its own image. That takes one image period at most.
        """
        while self.pending:
            header, camera_frame, candidates = self.pending[0]
            stamp = Time.from_msg(header.stamp)
            if self.tf_buffer.can_transform(self.world_frame, camera_frame, stamp):
                transform = self.tf_buffer.lookup_transform(
                    self.world_frame, camera_frame, stamp)
                self._fuse(header.stamp, transform, candidates)
            elif now - stamp < Duration(seconds=TF_WAIT):
                return
            self.pending.popleft()

    def _fuse(self, stamp, tf, candidates):
        """Average the poses from all visible markers and publish the box in the world frame."""
        T_world_camera = np.eye(4)
        T_world_camera[:3, :3] = _quat_rotation(tf.transform.rotation)
        T_world_camera[:3, 3] = [tf.transform.translation.x, tf.transform.translation.y,
                                 tf.transform.translation.z]
        T_world_box = T_world_camera @ markers.fuse(candidates)
        translation = T_world_box[:3, 3]
        pose = _pose_msg(translation, T_world_box[:3, :3])
        if self.latest_ground_truth:
            error = Float64MultiArray()
            error.data = [
                float(np.linalg.norm(translation - np.array([
                    self.latest_ground_truth.position.x, self.latest_ground_truth.position.y,
                    self.latest_ground_truth.position.z]))),
                abs(math.degrees(math.atan2(
                    math.sin(2 * math.atan2(pose.orientation.z, pose.orientation.w) -
                             2 * math.atan2(self.latest_ground_truth.orientation.z,
                                            self.latest_ground_truth.orientation.w)),
                    math.cos(2 * math.atan2(pose.orientation.z, pose.orientation.w) -
                             2 * math.atan2(self.latest_ground_truth.orientation.z,
                                            self.latest_ground_truth.orientation.w))))),
            ]
            self.error_publisher.publish(error)
        self._publish(pose, self.record.box.size, stamp)

    def _publish(self, pose, size, stamp):
        array = Detection3DArray()
        array.header.stamp = stamp
        array.header.frame_id = self.world_frame
        detection = Detection3D()
        detection.header = array.header
        detection.id = self.record.box.name if self.record else 'box'
        detection.bbox.center = pose
        detection.bbox.size.x, detection.bbox.size.y, detection.bbox.size.z = map(float, size)
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = 'logistics_box'
        hypothesis.hypothesis.score = 1.0
        hypothesis.pose.pose = pose
        hypothesis.pose.covariance = [0.0] * 36
        for i, variance in enumerate((0.0004, 0.0004, 0.0009, 0.0076, 0.0076, 0.0076)):
            hypothesis.pose.covariance[i * 6 + i] = variance
        detection.results.append(hypothesis)
        array.detections.append(detection)
        self.publisher.publish(array)


if __name__ == '__main__':
    run(ObjectPoseSource)
