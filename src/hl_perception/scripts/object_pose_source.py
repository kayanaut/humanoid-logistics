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

"""Publish the P1 box pose from simulator truth or ArUco fiducials plus RGB-D."""

import math
import signal
import threading

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose
from hl_gazebo import scenario as scenario_lib
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float64MultiArray
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
import yaml

FACE_AXES = {
    # Gazebo's box visual maps the top-face texture with a quarter-turn relative to the
    # OpenCV marker frame. Keep the measured correction here; the face normal and marker centre
    # are unchanged.
    'top': (2, np.array([0.0, 0.0, 1.0]),
            np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])),
    'x_plus': (0, np.array([1.0, 0.0, 0.0]),
               np.column_stack(([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]))),
    'x_minus': (0, np.array([-1.0, 0.0, 0.0]),
                np.column_stack(([0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0]))),
    'y_plus': (1, np.array([0.0, 1.0, 0.0]),
               np.column_stack(([1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]))),
    'y_minus': (1, np.array([0.0, -1.0, 0.0]),
                np.column_stack(([1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]))),
}


def _quat_rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def _xyzw_rotation(values):
    x, y, z, w = values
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


def marker_to_box(face, size):
    """T_box_marker for the oriented, outward-facing marker panels in scenario.py."""
    axis, normal, rotation = FACE_AXES[face]
    translation = normal * (float(size[axis]) / 2.0 + 0.0005)
    return rotation, translation


class ObjectPoseSource(Node):

    def __init__(self):
        super().__init__('hl_object_pose_source')
        self.declare_parameter('source', 'sim_ground_truth')
        self.declare_parameter('world_frame', 'map')
        self.declare_parameter('marker_size', 0.10)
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
        self.depth = None
        self.record = None
        self.latest_ground_truth = None
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        cv2.setNumThreads(1)
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.publisher = self.create_publisher(Detection3DArray, '/hl/objects', 10)
        self.error_publisher = self.create_publisher(
            Float64MultiArray, '/hl/perception/pose_error', 10)
        self.create_subscription(TFMessage, '/hl/sim/ground_truth/poses', self._ground_truth, 10)
        latched = rclpy.qos.QoSProfile(depth=1,
                                       durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
                                       reliability=rclpy.qos.ReliabilityPolicy.RELIABLE)
        from std_msgs.msg import String
        self.create_subscription(String, '/hl/sim/scenario', self._scenario, latched)
        self.create_subscription(CameraInfo, str(self.get_parameter('camera_info_topic').value),
                                 self._camera_info, qos_profile_sensor_data)
        self.create_subscription(Image, str(self.get_parameter('depth_topic').value),
                                 self._depth, qos_profile_sensor_data)
        self.create_subscription(Image, str(self.get_parameter('image_topic').value),
                                 self._image, qos_profile_sensor_data)
        self.get_logger().info(f'object source={self.source}, publishing /hl/objects')

    def _scenario(self, msg):
        data = yaml.safe_load(msg.data)
        data['box'] = scenario_lib.Box(**data['box'])
        self.record = scenario_lib.Scenario(**data)

    def _camera_info(self, msg):
        self.camera_info = msg

    def _depth(self, msg):
        try:
            self.depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as error:  # noqa: BLE001
            self.get_logger().warning(f'depth conversion failed: {error}')

    def _ground_truth(self, msg):
        if self.record is None:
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

    def _depth_translation(self, center, info):
        if self.depth is None:
            return None
        u, v = int(round(float(center[0]))), int(round(float(center[1])))
        h, w = self.depth.shape[:2]
        if not (4 <= u < w - 4 and 4 <= v < h - 4):
            return None
        values = np.asarray(self.depth[v-2:v+3, u-2:u+3], float).reshape(-1)
        if self.depth.dtype == np.uint16:
            values *= 0.001
        valid = values[np.isfinite(values) & (values > 0.2) & (values < 10.0)]
        if valid.size < 5:
            return None
        depth = float(np.median(valid))
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        return np.array([(center[0] - cx) * depth / fx,
                         (center[1] - cy) * depth / fy, depth])

    def _image(self, msg):
        if self.source != 'fiducial' or self.record is None or self.camera_info is None:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as error:  # noqa: BLE001
            self.get_logger().warning(f'image conversion failed: {error}')
            return
        if frame.ndim == 2:
            gray = frame
        elif msg.encoding.lower().startswith('rgb'):
            gray = cv2.cvtColor(frame, cv2.COLOR_RGB2GRAY)
        else:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary)
        if ids is None:
            return
        info = self.camera_info
        camera = np.array(info.k, dtype=np.float64).reshape(3, 3)
        distortion = np.asarray(info.d, dtype=np.float64)
        rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
            corners, self.marker_size, camera, distortion)
        face_for_id = {int(marker): face for face, marker in self.record.box.markers.items()}
        candidates = []
        for index, marker_id in enumerate(ids.reshape(-1)):
            face = face_for_id.get(int(marker_id))
            if face is None:
                continue
            rotation_camera_marker, _ = cv2.Rodrigues(rvecs[index][0])
            center_pixel = np.mean(corners[index][0], axis=0)
            translation = self._depth_translation(center_pixel, info)
            if translation is None:
                translation = tvecs[index][0]
            T_camera_marker = np.eye(4)
            T_camera_marker[:3, :3] = rotation_camera_marker
            T_camera_marker[:3, 3] = translation
            R_box_marker, t_box_marker = marker_to_box(face, self.record.box.size)
            T_box_marker = np.eye(4)
            T_box_marker[:3, :3] = R_box_marker
            T_box_marker[:3, 3] = t_box_marker
            T_camera_box = T_camera_marker @ np.linalg.inv(T_box_marker)
            candidates.append(T_camera_box)
        if not candidates:
            return
        try:
            tf = self.tf_buffer.lookup_transform(
                # Gazebo stamps RGB-D frames at render time, ahead of the bridged TF stream by
                # up to several frames. P1 is a stationary cell, so use the latest camera pose
                # rather than dropping every marker frame as a future extrapolation.
                self.world_frame, info.header.frame_id, Time(),
                timeout=Duration(seconds=0.1))
        except Exception as error:  # noqa: BLE001
            self.get_logger().debug(f'no camera transform yet: {error}')
            return
        T_world_camera = np.eye(4)
        T_world_camera[:3, :3] = _quat_rotation(tf.transform.rotation)
        T_world_camera[:3, 3] = [tf.transform.translation.x, tf.transform.translation.y,
                                 tf.transform.translation.z]
        world_candidates = [T_world_camera @ candidate for candidate in candidates]
        # Multiple visible faces give independent estimates; median translation rejects a bad
        # corner/occlusion and the quaternion mean avoids angle wrap near +/- pi.
        translations = np.asarray([T[:3, 3] for T in world_candidates])
        translation = np.median(translations, axis=0)
        quaternions = np.asarray([_rotation_quat(T[:3, :3]) for T in world_candidates])
        reference = quaternions[0]
        quaternions[np.sum(quaternions * reference, axis=1) < 0] *= -1
        _, vectors = np.linalg.eigh(quaternions.T @ quaternions)
        quaternion = vectors[:, -1]
        if quaternion[3] < 0:
            quaternion = -quaternion
        rotation = _xyzw_rotation(quaternion)
        pose = _pose_msg(translation, rotation)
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
        self._publish(pose, self.record.box.size, msg.header.stamp)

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


def main():
    # Finish the current callback before SIGINT tears down the ROS context.
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGTERM)
    node = ObjectPoseSource()
    executor = rclpy.get_global_executor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not stop.is_set():
            executor.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    except (RuntimeError, TypeError) as error:
        # rclpy can wake a subscription after SIGINT has shut down the context. That is a normal
        # executor teardown race; surface callback errors while the node is still meant to run.
        if rclpy.ok():
            raise
        node.get_logger().debug(f'ignoring executor shutdown race: {error}')
    finally:
        executor.remove_node(node)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
