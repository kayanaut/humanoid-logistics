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

"""Capture P3 fall, foot-motion, torque, policy and velocity evidence while Gazebo runs."""

import argparse
from collections import deque
import csv
import json
import math
import pathlib
import sys

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from p3_tracking import AveragedTracking, AVERAGING_WINDOW_S
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener


def attitude(q):
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z),
                      1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
    return roll, pitch


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def compose(parent, child):
    """Return the planar pose child (x, y, yaw), given in a frame at parent, in parent's frame."""
    x, y, yaw = parent
    return (x + math.cos(yaw) * child[0] - math.sin(yaw) * child[1],
            y + math.sin(yaw) * child[0] + math.cos(yaw) * child[1],
            math.atan2(math.sin(yaw + child[2]), math.cos(yaw + child[2])))


class P3Monitor(Node):

    def __init__(self, output, fall_tilt_rad, fall_height_m):
        super().__init__('p3_trial_monitor')
        self.output = pathlib.Path(output)
        self.output.mkdir(parents=True, exist_ok=True)
        self.declare_parameter('ground_truth_required', False)
        self.ground_truth_required = self.get_parameter('ground_truth_required').value
        self.declare_parameter('ground_truth_topic', '/hl/p3/ground_truth/odom')
        ground_truth_topic = self.get_parameter('ground_truth_topic').value
        self.fall_tilt = fall_tilt_rad
        self.fall_height = fall_height_m
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.command = (0.0, 0.0, 0.0)
        self.roll = self.pitch = 0.0
        self.max_roll = self.max_pitch = 0.0
        self.min_pelvis_z = None
        self.max_pelvis_z = None
        # P3 starts with Gazebo Sim 8's default attached state; later transitions are explicit.
        self.support_attached = True
        self.support_known = True
        self.torque_peak_nm = 0.0
        self.max_effort_ratio = 0.0
        self.saturated_joint_samples = 0
        self.last_contact_features = {'left': {}, 'right': {}}
        self.slip_distance_m = 0.0
        self.slip_time_s = 0.0
        self.slip_samples = 0
        self.foot_contact_history = deque(maxlen=8192)
        self.foot_contact_messages = 0
        self.foot_contact_entity_messages = 0
        self.foot_contact_entities = set()
        self.foot_contact_samples = {'left': 0, 'right': 0}
        self.foot_contact_time_s = {'left': 0.0, 'right': 0.0}
        self.swing_clearance_peak_m = 0.0
        self.command_x_sq = self.command_y_sq = self.command_yaw_sq = 0.0
        self.unsupported_x_sq = self.unsupported_y_sq = self.unsupported_yaw_sq = 0.0
        self.unsupported_samples = 0
        self.averaged_tracking = AveragedTracking()
        self.gt_position_error_sq = self.gt_yaw_error_sq = 0.0
        self.gt_velocity_error_sq = 0.0
        self.gt_samples = 0
        # The map pose (map -> odom -> base) against ground truth: the localization error.
        self.map_position_error_sq = self.map_yaw_error_sq = 0.0
        self.map_position_error_max = 0.0
        self.map_samples = 0
        self.ground_truth = None
        self.ground_truth_sim_s = None
        self.ground_truth_history = deque(maxlen=200)
        self.tracking_ground_truth_samples = 0
        self.velocity_samples = 0
        self.fall_time_s = None
        self.started_sim_s = None
        self.last_sim_s = None
        self.stream = (self.output / 'metrics.csv').open('w', newline='')
        self.writer = csv.writer(self.stream)
        self.writer.writerow([
            'sim_time_s', 'supported', 'support_state_known', 'pelvis_z_m',
            'roll_rad', 'pitch_rad',
            'cmd_vx_m_s', 'actual_vx_m_s', 'cmd_vy_m_s', 'actual_vy_m_s',
            'odom_est_vx_m_s', 'odom_est_vy_m_s', 'cmd_wz_rad_s', 'actual_wz_rad_s',
            'actual_velocity_source', 'left_foot_contact', 'right_foot_contact',
            'left_ankle_clearance_m', 'right_ankle_clearance_m', 'slip_distance_m',
            'torque_peak_nm', 'hal_effort_ratio', 'hal_saturated_joint_count',
            'map_x_m', 'map_y_m', 'ground_truth_x_m', 'ground_truth_y_m',
        ])
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_command, 10)
        self.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(DiagnosticArray, '/hl/hal/stats', self.on_hal, 10)
        self.create_subscription(String, '/hl/p3/support_state', self.on_support, 10)
        stop_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.estop_pub = self.create_publisher(Bool, '/hl/safety/estop', stop_qos)
        self.command_pub = self.create_publisher(TwistStamped, '/cmd_vel_teleop', 1)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        if ground_truth_topic:
            self.create_subscription(Odometry, ground_truth_topic, self.on_ground_truth, 10)
        self.create_subscription(
            Contacts, '/hl/p3/contact/ground', self.on_contacts, qos_profile_sensor_data)

    def on_contacts(self, message):
        stamp = message.header.stamp
        sim_s = stamp.sec + stamp.nanosec * 1.0e-9
        self.foot_contact_messages += 1
        contact_points = {'left': {}, 'right': {}}
        for contact in message.contacts:
            for entity in (contact.collision1, contact.collision2):
                name = entity.name.lower()
                for side in ('left', 'right'):
                    if f'{side}_ankle_roll_link' in name:
                        if contact.positions:
                            points = contact_points[side].setdefault(entity.name, [])
                            points.extend((point.x, point.y) for point in contact.positions)
                        self.foot_contact_entities.add(entity.name)
        colliding_sides = {side for side, points in contact_points.items() if points}
        self.foot_contact_history.append((
            sim_s, 'left' in colliding_sides, 'right' in colliding_sides))
        if colliding_sides:
            self.foot_contact_entity_messages += 1
        for side, points in contact_points.items():
            features = {
                name: (sum(point[0] for point in feature_points) / len(feature_points),
                       sum(point[1] for point in feature_points) / len(feature_points))
                for name, feature_points in points.items()
            }
            previous = self.last_contact_features[side]
            displacements = []
            elapsed = []
            for name, (x, y) in features.items():
                if name not in previous:
                    continue
                old_sim_s, old_x, old_y = previous[name]
                dt = sim_s - old_sim_s
                if 0.0 < dt <= 0.05:
                    displacements.append(math.hypot(x - old_x, y - old_y))
                    elapsed.append(dt)
            if displacements:
                self.slip_distance_m += sum(displacements) / len(displacements)
                self.slip_time_s += sum(elapsed) / len(elapsed)
                self.slip_samples += 1
            self.last_contact_features[side] = {
                name: (sim_s, x, y) for name, (x, y) in features.items()
            }

    def on_command(self, message):
        self.command = (message.twist.linear.x, message.twist.linear.y,
                        message.twist.angular.z)

    def on_ground_truth(self, message):
        self.ground_truth = message
        self.ground_truth_sim_s = (message.header.stamp.sec +
                                   message.header.stamp.nanosec * 1.0e-9)
        self.ground_truth_history.append((self.ground_truth_sim_s, message))
        actual = message.twist.twist
        self.command_x_sq += (self.command[0] - actual.linear.x) ** 2
        self.command_y_sq += (self.command[1] - actual.linear.y) ** 2
        self.command_yaw_sq += (self.command[2] - actual.angular.z) ** 2
        self.velocity_samples += 1
        self.tracking_ground_truth_samples += 1
        if self.support_known and not self.support_attached:
            self.unsupported_x_sq += (self.command[0] - actual.linear.x) ** 2
            self.unsupported_y_sq += (self.command[1] - actual.linear.y) ** 2
            self.unsupported_yaw_sq += (self.command[2] - actual.angular.z) ** 2
            self.unsupported_samples += 1
            self.averaged_tracking.add(
                self.ground_truth_sim_s, self.command[0] - actual.linear.x,
                self.command[1] - actual.linear.y, self.command[2] - actual.angular.z)

    def on_imu(self, message):
        self.roll, self.pitch = attitude(message.orientation)
        self.max_roll = max(self.max_roll, abs(self.roll))
        self.max_pitch = max(self.max_pitch, abs(self.pitch))

    def on_joints(self, message):
        self.torque_peak_nm = max((abs(value) for value in message.effort), default=0.0)

    def on_hal(self, message):
        for status in message.status:
            values = {item.key: item.value for item in status.values}
            try:
                self.max_effort_ratio = max(
                    self.max_effort_ratio, float(values.get('max_effort_ratio', 0.0)))
                names = values.get('saturated_joints', '').strip()
                if names and names not in ('none', '[]'):
                    self.saturated_joint_samples += 1
            except ValueError:
                continue

    def on_support(self, message):
        if message.data not in ('attached', 'detached'):
            self.get_logger().warning(f'Ignoring unknown Gazebo support state: {message.data!r}')
            return
        self.support_attached = message.data == 'attached'
        self.support_known = True

    def frame_world(self, frame):
        transform = self.tf_buffer.lookup_transform('odom', frame, Time())
        point = transform.transform.translation
        return point.x, point.y, point.z

    def map_pose(self, odom_pose):
        """Return the odometry pose in the map frame, or None while map -> odom is unknown."""
        try:
            transform = self.tf_buffer.lookup_transform('map', 'odom', Time()).transform
        except Exception:
            return None
        return compose((transform.translation.x, transform.translation.y,
                        yaw_of(transform.rotation)), odom_pose)

    def on_odom(self, odom):
        sim_s = odom.header.stamp.sec + odom.header.stamp.nanosec * 1.0e-9
        previous_sim_s = self.last_sim_s
        if self.started_sim_s is None:
            self.started_sim_s = sim_s
        self.last_sim_s = sim_s
        estimate_x = odom.twist.twist.linear.x
        estimate_y = odom.twist.twist.linear.y
        tracking_x = estimate_x
        tracking_y = estimate_y
        tracking_yaw = odom.twist.twist.angular.z
        nearest_ground_truth = min(
            self.ground_truth_history,
            key=lambda sample: abs(sim_s - sample[0]), default=None)
        gt_aligned = nearest_ground_truth is not None and \
            abs(sim_s - nearest_ground_truth[0]) <= 0.05
        ground_truth = nearest_ground_truth[1] if gt_aligned else None
        actual_source = 'gazebo_ground_truth' if gt_aligned else \
            'unaligned_estimate' if self.ground_truth_history else 'odometry_estimate'
        if gt_aligned:
            estimated = odom.pose.pose
            reference = ground_truth.pose.pose
            dx = estimated.position.x - reference.position.x
            dy = estimated.position.y - reference.position.y
            self.gt_position_error_sq += dx * dx + dy * dy
            q_est = estimated.orientation
            q_gt = reference.orientation
            yaw_error = yaw_of(q_est) - yaw_of(q_gt)
            self.gt_yaw_error_sq += math.atan2(math.sin(yaw_error), math.cos(yaw_error)) ** 2
            tracking_x = ground_truth.twist.twist.linear.x
            tracking_y = ground_truth.twist.twist.linear.y
            tracking_yaw = ground_truth.twist.twist.angular.z
            self.gt_velocity_error_sq += (estimate_x - tracking_x) ** 2 + \
                (estimate_y - tracking_y) ** 2
            self.gt_samples += 1
        in_map = self.map_pose((odom.pose.pose.position.x, odom.pose.pose.position.y,
                                yaw_of(odom.pose.pose.orientation)))
        if gt_aligned and in_map is not None:
            reference = ground_truth.pose.pose
            error = math.hypot(in_map[0] - reference.position.x,
                               in_map[1] - reference.position.y)
            yaw_error = in_map[2] - yaw_of(reference.orientation)
            self.map_position_error_sq += error * error
            self.map_yaw_error_sq += math.atan2(math.sin(yaw_error), math.cos(yaw_error)) ** 2
            self.map_position_error_max = max(self.map_position_error_max, error)
            self.map_samples += 1
        height_correction = 0.0
        try:
            estimated_pelvis_z = self.frame_world('pelvis')[2]
            if gt_aligned:
                pelvis_z = ground_truth.pose.pose.position.z
                height_correction = pelvis_z - estimated_pelvis_z
            else:
                pelvis_z = estimated_pelvis_z
            self.min_pelvis_z = (pelvis_z if self.min_pelvis_z is None else
                                 min(self.min_pelvis_z, pelvis_z))
            self.max_pelvis_z = (pelvis_z if self.max_pelvis_z is None else
                                 max(self.max_pelvis_z, pelvis_z))
        except Exception:
            pelvis_z = float('nan')
        side_contacts = {}
        contact_sample = min(
            self.foot_contact_history,
            key=lambda sample: abs(sim_s - sample[0]), default=None)
        contact_aligned = contact_sample is not None and \
            abs(sim_s - contact_sample[0]) <= 0.05
        for side, index in (('left', 1), ('right', 2)):
            active = contact_aligned and contact_sample[index]
            side_contacts[side] = active
            if active:
                self.foot_contact_samples[side] += 1
                if previous_sim_s is not None:
                    self.foot_contact_time_s[side] += max(0.0, sim_s - previous_sim_s)
        clearances = []
        for side in ('left', 'right'):
            try:
                point = self.frame_world(f'{side}_ankle_roll_link')
            except Exception:
                clearances.append(float('nan'))
                continue
            if gt_aligned:
                point = (point[0], point[1], point[2] + height_correction)
            clearance = point[2]
            clearances.append(clearance)
            self.swing_clearance_peak_m = max(self.swing_clearance_peak_m, clearance)
        if self.fall_time_s is None and (
                abs(self.roll) > self.fall_tilt or abs(self.pitch) > self.fall_tilt or
                (math.isfinite(pelvis_z) and pelvis_z < self.fall_height)):
            self.fall_time_s = sim_s
            self.estop_pub.publish(Bool(data=True))
            stop = TwistStamped()
            stop.header.stamp = self.get_clock().now().to_msg()
            stop.header.frame_id = 'base_footprint'
            self.command_pub.publish(stop)
            print(f'P3_FALL sim_time_s={sim_s:.3f}', flush=True)
        self.writer.writerow([
            f'{sim_s:.3f}', self.support_attached, self.support_known,
            f'{pelvis_z:.4f}' if math.isfinite(pelvis_z) else 'nan',
            f'{self.roll:.4f}', f'{self.pitch:.4f}', f'{self.command[0]:.4f}',
            f'{tracking_x:.4f}', f'{self.command[1]:.4f}', f'{tracking_y:.4f}',
            f'{estimate_x:.4f}', f'{estimate_y:.4f}', f'{self.command[2]:.4f}',
            f'{tracking_yaw:.4f}', actual_source,
            side_contacts['left'], side_contacts['right'],
            f'{clearances[0]:.4f}', f'{clearances[1]:.4f}', f'{self.slip_distance_m:.4f}',
            f'{self.torque_peak_nm:.4f}', f'{self.max_effort_ratio:.4f}',
            self.saturated_joint_samples,
            *((f'{in_map[0]:.4f}', f'{in_map[1]:.4f}') if in_map else ('nan', 'nan')),
            *((f'{ground_truth.pose.pose.position.x:.4f}',
               f'{ground_truth.pose.pose.position.y:.4f}') if gt_aligned else ('nan', 'nan')),
        ])
        self.stream.flush()

    def summary(self):
        if self.ground_truth_required and not self.tracking_ground_truth_samples:
            tracking_source = 'unavailable'
        elif self.tracking_ground_truth_samples == self.velocity_samples and self.velocity_samples:
            tracking_source = 'gazebo_ground_truth'
        elif self.tracking_ground_truth_samples:
            tracking_source = 'mixed'
        else:
            tracking_source = 'odometry_estimate'
        averaged = self.averaged_tracking.rmse()
        return {
            'result': 'fall' if self.fall_time_s is not None else 'recorded',
            'fall_count': 1 if self.fall_time_s is not None else 0,
            'fall_sim_time_s': self.fall_time_s,
            'active_sim_time_s': (self.last_sim_s - self.started_sim_s)
            if self.last_sim_s is not None else 0.0,
            'max_abs_roll_rad': self.max_roll,
            'max_abs_pitch_rad': self.max_pitch,
            'min_pelvis_height_m': self.min_pelvis_z,
            'max_pelvis_height_m': self.max_pelvis_z,
            'foot_slip_distance_m': self.slip_distance_m,
            'foot_slip_time_s': self.slip_time_s,
            'foot_slip_samples': self.slip_samples,
            'foot_slip_method': 'mean motion of persistent ankle collision contacts per side',
            'foot_contact_evidence': self.foot_contact_entity_messages > 0,
            'foot_contact_messages': self.foot_contact_messages,
            'foot_contact_entity_messages': self.foot_contact_entity_messages,
            'foot_contact_entities': sorted(self.foot_contact_entities),
            'left_foot_contact_samples': self.foot_contact_samples['left'],
            'right_foot_contact_samples': self.foot_contact_samples['right'],
            'left_foot_contact_time_s': self.foot_contact_time_s['left'],
            'right_foot_contact_time_s': self.foot_contact_time_s['right'],
            'ankle_link_swing_clearance_peak_m': self.swing_clearance_peak_m,
            'peak_joint_torque_nm': self.torque_peak_nm,
            'max_hal_effort_ratio': self.max_effort_ratio,
            'hal_saturated_joint_samples': self.saturated_joint_samples,
            'velocity_rmse_x_m_s': math.sqrt(self.command_x_sq / self.velocity_samples)
            if self.velocity_samples else None,
            'velocity_rmse_y_m_s': math.sqrt(self.command_y_sq / self.velocity_samples)
            if self.velocity_samples else None,
            'velocity_rmse_xy_m_s': math.sqrt(
                (self.command_x_sq + self.command_y_sq) / self.velocity_samples)
            if self.velocity_samples else None,
            'velocity_rmse_yaw_rad_s': math.sqrt(self.command_yaw_sq / self.velocity_samples)
            if self.velocity_samples else None,
            'unsupported_velocity_rmse_x_m_s': math.sqrt(
                self.unsupported_x_sq / self.unsupported_samples)
            if self.unsupported_samples else None,
            'unsupported_velocity_rmse_y_m_s': math.sqrt(
                self.unsupported_y_sq / self.unsupported_samples)
            if self.unsupported_samples else None,
            'unsupported_velocity_rmse_xy_m_s': math.sqrt(
                (self.unsupported_x_sq + self.unsupported_y_sq) / self.unsupported_samples)
            if self.unsupported_samples else None,
            'unsupported_velocity_rmse_yaw_rad_s': math.sqrt(
                self.unsupported_yaw_sq / self.unsupported_samples)
            if self.unsupported_samples else None,
            'unsupported_velocity_tracking_samples': self.unsupported_samples,
            'averaged_velocity_window_s': AVERAGING_WINDOW_S,
            'averaged_velocity_rmse_x_m_s': averaged['x'],
            'averaged_velocity_rmse_y_m_s': averaged['y'],
            'averaged_velocity_rmse_xy_m_s': averaged['xy'],
            'averaged_velocity_rmse_yaw_rad_s': averaged['yaw'],
            'averaged_velocity_tracking_samples': self.averaged_tracking.samples,
            'velocity_tracking_samples': self.velocity_samples,
            'tracking_ground_truth_samples': self.tracking_ground_truth_samples,
            'velocity_tracking_source': tracking_source,
            'estimator_ground_truth_samples': self.gt_samples,
            'estimator_position_rmse_m': math.sqrt(self.gt_position_error_sq / self.gt_samples)
            if self.gt_samples else None,
            'estimator_yaw_rmse_rad': math.sqrt(self.gt_yaw_error_sq / self.gt_samples)
            if self.gt_samples else None,
            'estimator_velocity_rmse_m_s': math.sqrt(self.gt_velocity_error_sq / self.gt_samples)
            if self.gt_samples else None,
            'localization_ground_truth_samples': self.map_samples,
            'localization_position_rmse_m': math.sqrt(
                self.map_position_error_sq / self.map_samples) if self.map_samples else None,
            'localization_yaw_rmse_rad': math.sqrt(self.map_yaw_error_sq / self.map_samples)
            if self.map_samples else None,
            'localization_position_max_m': self.map_position_error_max
            if self.map_samples else None,
        }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=pathlib.Path, required=True)
    parser.add_argument('--fall-tilt-rad', type=float, default=0.9)
    parser.add_argument('--fall-height-m', type=float, default=0.55)
    args, ros_args = parser.parse_known_args(argv)
    rclpy.init(args=ros_args)
    node = P3Monitor(args.output, args.fall_tilt_rad, args.fall_height_m)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        summary = node.summary()
        (args.output / 'metrics.json').write_text(json.dumps(summary, indent=2) + '\n')
        if not node.stream.closed:
            node.stream.close()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
    return 2 if node.fall_time_s is not None else 0


if __name__ == '__main__':
    sys.exit(main())
