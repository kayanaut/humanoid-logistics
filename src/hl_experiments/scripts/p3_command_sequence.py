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

"""Run the reusable 60-second AGILE reference or the 65-second Gazebo pilot sequence."""

import argparse
import csv
import datetime
import json
import math
import pathlib
import sys
import time

from geometry_msgs.msg import Twist, TwistStamped
from p3_profiles import PROFILES, stage_at
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, Empty, String


def attitude(q):
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z),
                      1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
    return roll, pitch


class CommandSequence(Node):

    def __init__(self, profile, output, require_support, ready_timeout, direct_cmd_vel,
                 enable_nvidia_policy, policy_controller):
        super().__init__('p3_command_sequence')
        self.profile = profile
        self.schedule = PROFILES[profile]
        self.requires_support_release = profile in (
            'pilot', 'velocity_step', 'velocity_ramp', 'turn_step')
        self.output = pathlib.Path(output)
        self.require_support = require_support
        self.ready_timeout = ready_timeout
        self.direct_cmd_vel = direct_cmd_vel
        self.enable_nvidia_policy = enable_nvidia_policy
        self.policy_client = (AsyncParameterClient(self, policy_controller)
                              if enable_nvidia_policy else None)
        self.policy_command_started_wall = None
        self.policy_enable_future = None
        self.policy_enabled = not enable_nvidia_policy
        self.started_wall = time.monotonic()
        self.start_sim_ns = None
        self.profile_start_sim_ns = None
        self.imu_ready = False
        self.joints_ready = False
        self.policy_ready = profile not in (
            'pilot', 'velocity_step', 'velocity_ramp', 'turn_step') and \
            not enable_nvidia_policy
        # Gazebo Sim 8 attaches DetachableJoint by default and publishes state on transitions.
        self.support_attached = require_support
        self.support_released = False
        self.support_release_sent = False
        self.support_release_started_s = None
        self.finished = False
        self.fell = False
        self.last_command_sim_ns = None
        self.last_command = (0.0, 0.0)
        self.commanded_distance_m = 0.0
        self.commanded_turn_rad = 0.0
        self.command_pub = self.create_publisher(
            Twist if direct_cmd_vel else TwistStamped,
            '/cmd_vel' if direct_cmd_vel else '/cmd_vel_teleop', 10)
        self.release_pub = self.create_publisher(Empty, '/hl/p3/release_support', 1)
        stop_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.estop_pub = self.create_publisher(Bool, '/hl/safety/estop', stop_qos)
        self.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(String, '/hl/p3/support_state', self.on_support, 10)
        self.create_subscription(JointState, '/hl/policy/joint_targets', self.on_policy, 10)
        self.stream = self.output.open('w', newline='')
        self.writer = csv.writer(self.stream)
        self.writer.writerow(['sim_time_s', 'wall_elapsed_s', 'stage', 'vx_m_s', 'vy_m_s',
                              'wz_rad_s', 'support_attached'])
        self.timer = self.create_timer(0.02, self.tick)

    def on_imu(self, message):
        self.imu_ready = True
        roll, pitch = attitude(message.orientation)
        if self.profile == 'pilot' and (abs(roll) > 0.9 or abs(pitch) > 0.9):
            self.fell = True

    def on_joints(self, _message):
        self.joints_ready = True

    def on_policy(self, _message):
        self.policy_ready = True

    def on_support(self, message):
        if message.data not in ('attached', 'detached'):
            self.get_logger().warning(f'Ignoring unknown Gazebo support state: {message.data!r}')
            return
        self.support_attached = message.data == 'attached'

    def activate_nvidia_policy(self, now):
        if not self.enable_nvidia_policy or self.policy_enabled:
            return
        self.publish(0.0, 0.0, 0.0, now)
        if self.policy_command_started_wall is None:
            self.policy_command_started_wall = time.monotonic()
        if self.policy_enable_future is None:
            if time.monotonic() - self.policy_command_started_wall < 1.0 or \
                    not self.policy_client.services_are_ready():
                return
            self.policy_enable_future = self.policy_client.set_parameters([
                Parameter(name='blend_ratio', value=1.0)])
            return
        if not self.policy_enable_future.done():
            return
        response = self.policy_enable_future.result()
        if not response.results or not response.results[0].successful:
            reason = response.results[0].reason if response.results else 'empty parameter result'
            print('P3_POLICY_ENABLE_FAILED ' + json.dumps({'reason': reason}), flush=True)
            self.destroy_node()
            rclpy.shutdown()
            return
        self.policy_enabled = True
        self.policy_ready = True

    def publish(self, vx, vy, wz, now):
        if self.direct_cmd_vel:
            message = Twist()
            message.linear.x = vx
            message.linear.y = vy
            message.angular.z = wz
        else:
            message = TwistStamped()
            message.header.stamp = now.to_msg()
            message.header.frame_id = 'base_footprint'
            message.twist.linear.x = vx
            message.twist.linear.y = vy
            message.twist.angular.z = wz
        self.command_pub.publish(message)

    def tick(self):
        now = self.get_clock().now()
        elapsed_wall = time.monotonic() - self.started_wall
        self.activate_nvidia_policy(now)
        if not rclpy.ok():
            return
        if self.start_sim_ns is None:
            state_ready = self.direct_cmd_vel or (self.imu_ready and self.joints_ready)
            if not (state_ready and self.policy_ready and
                    (not self.require_support or self.support_attached)):
                if self.direct_cmd_vel and self.policy_enabled:
                    self.publish(0.0, 0.0, 0.0, now)
                if elapsed_wall > self.ready_timeout:
                    print('P3_NOT_READY ' + json.dumps({
                        'imu': self.imu_ready, 'joint_states': self.joints_ready,
                        'policy_target': self.policy_ready, 'support': self.support_attached,
                        'nvidia_policy_enabled': self.policy_enabled,
                    }), flush=True)
                    self.destroy_node()
                    rclpy.shutdown()
                return
            self.start_sim_ns = now.nanoseconds
            print('P3_READY ' + json.dumps({
                'wall_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
                'startup_wall_s': round(elapsed_wall, 3),
                'sim_start_ns': self.start_sim_ns,
                'profile': self.profile,
                'nvidia_policy_enabled': self.enable_nvidia_policy,
            }), flush=True)
        elapsed_since_ready = max(0.0, (now.nanoseconds - self.start_sim_ns) * 1.0e-9)
        if self.last_command_sim_ns is not None:
            delta_s = max(0.0, (now.nanoseconds - self.last_command_sim_ns) * 1.0e-9)
            self.commanded_distance_m += self.last_command[0] * delta_s
            self.commanded_turn_rad += self.last_command[1] * delta_s
        self.last_command_sim_ns = now.nanoseconds
        if self.fell:
            self.publish(0.0, 0.0, 0.0, now)
            self.estop_pub.publish(Bool(data=True))
            print('P3_FALL ' + json.dumps({
                'sim_time_s': round(elapsed_since_ready, 3),
                'wall_elapsed_s': round(elapsed_wall, 3),
            }), flush=True)
            self.finished = True
            self.stream.flush()
            self.destroy_node()
            rclpy.shutdown()
            return

        if self.requires_support_release and not self.support_released:
            if elapsed_since_ready >= 5.0:
                if self.support_attached and not self.support_release_sent:
                    self.release_pub.publish(Empty())
                    self.support_release_sent = True
                    self.support_release_started_s = elapsed_since_ready
                elif not self.support_attached:
                    self.support_released = True
            if self.support_release_started_s is not None and elapsed_since_ready > 7.0 and \
                    self.support_attached:
                print('P3_SUPPORT_RELEASE_FAILED ' + json.dumps({
                    'sim_time_s': elapsed_since_ready,
                }), flush=True)
                self.estop_pub.publish(Bool(data=True))
                self.finished = False
                self.destroy_node()
                rclpy.shutdown()
                return
            if not self.support_released:
                self.publish(0.0, 0.0, 0.0, now)
                self.last_command = (0.0, 0.0)
                self.writer.writerow([
                    f'{elapsed_since_ready:.3f}', f'{elapsed_wall:.3f}',
                    'supported_ramp' if elapsed_since_ready < 5.0 else 'support_release_wait',
                    0.0, 0.0, 0.0, self.support_attached])
                self.stream.flush()
                return
        if self.profile_start_sim_ns is None:
            self.profile_start_sim_ns = now.nanoseconds
        elapsed_sim = max(0.0, (now.nanoseconds - self.profile_start_sim_ns) * 1.0e-9)
        stage, vx, wz, stage_start = stage_at(self.schedule, elapsed_sim)
        if self.profile == 'velocity_ramp' and stage == 'ramp_up':
            vx = 0.4 * min(1.0, max(0.0, (elapsed_sim - stage_start) / 20.0))
        elif self.profile == 'velocity_ramp' and stage == 'ramp_down':
            vx = 0.4 * max(0.0, 1.0 - (elapsed_sim - stage_start) / 15.0)
        if stage == 'complete':
            stage, vx, wz = 'complete', 0.0, 0.0
            self.publish(vx, 0.0, wz, now)
            result = {
                'profile': self.profile,
                'active_sim_s': round(elapsed_since_ready, 3),
                'wall_elapsed_s': round(elapsed_wall, 3),
                'support_release_requested': self.support_release_sent,
                'support_released': self.support_released,
                'release_support_at_sim_s': 5.0 if self.requires_support_release else None,
                'forward_distance_commanded_m': round(self.commanded_distance_m, 4),
                'turn_angle_commanded_rad': round(self.commanded_turn_rad, 4),
                'result': 'complete',
            }
            self.writer.writerow([elapsed_since_ready, elapsed_wall, stage, vx, 0.0, wz,
                                  self.support_attached])
            self.stream.flush()
            print('P3_SEQUENCE_DONE ' + json.dumps(result), flush=True)
            self.finished = True
            self.destroy_node()
            rclpy.shutdown()
            return
        self.publish(vx, 0.0, wz, now)
        self.last_command = (vx, wz)
        self.writer.writerow([
            f'{elapsed_since_ready:.3f}', f'{elapsed_wall:.3f}', stage, vx, 0.0, wz,
            self.support_attached])
        self.stream.flush()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', choices=('reference', 'pilot', 'velocity_step',
                                              'velocity_ramp', 'turn_step'),
                        default='reference')
    parser.add_argument('--output', type=pathlib.Path, default=pathlib.Path('p3_commands.csv'))
    parser.add_argument('--require-support', action='store_true')
    parser.add_argument('--direct-cmd-vel', action='store_true',
                        help='publish geometry_msgs/Twist to /cmd_vel for NVIDIA MuJoCo bringup')
    parser.add_argument('--enable-nvidia-policy', action='store_true',
                        help='after a zero command, set NVIDIA safety_controller blend_ratio to 1')
    parser.add_argument('--policy-controller', default='safety_controller',
                        help='NVIDIA safety controller node name')
    parser.add_argument('--ready-timeout', type=float, default=120.0)
    args, ros_args = parser.parse_known_args(argv)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.enable_nvidia_policy and not args.direct_cmd_vel:
        parser.error('--enable-nvidia-policy requires --direct-cmd-vel')
    if args.enable_nvidia_policy and args.profile != 'reference':
        parser.error('--enable-nvidia-policy is only for the reference profile')
    rclpy.init(args=ros_args)
    node = CommandSequence(args.profile, args.output, args.require_support, args.ready_timeout,
                           args.direct_cmd_vel, args.enable_nvidia_policy,
                           args.policy_controller)
    try:
        rclpy.spin(node)
    finally:
        if not node.stream.closed:
            node.stream.close()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
    return 2 if node.fell else 0 if node.finished else 1


if __name__ == '__main__':
    sys.exit(main())
