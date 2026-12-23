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
Release the P3 support after a five-second ramp and navigate a repeatable course.

A goal succeeds only if Nav2 (or the mission) reports success and simulator ground truth puts the
robot within the arrival tolerance of the goal. A success that ground truth contradicts ends the
trial as false_arrival: the localization, not the walking, missed the goal.
"""

import argparse
import json
import math
import pathlib
import sys
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from hl_msgs.action import ExecuteMission
from lifecycle_msgs.msg import TransitionEvent
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from p3_course import (arrival, ARRIVAL_TOLERANCE_M, ARRIVAL_YAW_TOLERANCE_RAD, DEFAULT_COURSE,
                       first_message_time, LIDAR_TIMEOUT_S, parse_waypoint, station_goals)
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState, PointCloud2
from std_msgs.msg import Empty, String
import yaml

GROUND_TRUTH_MAX_AGE_S = 0.5    # sim time; ground truth arrives at 50 Hz
MISSION_ARRIVAL_WAIT_S = 1.0    # wall time for the last Nav2 status after the mission result


def yaw_of(orientation):
    return math.atan2(2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
                      1.0 - 2.0 * (orientation.y ** 2 + orientation.z ** 2))


class NavigationTrial(Node):

    def __init__(self, output, waypoints, runs, startup_timeout, goal_timeout,
                 lidar_timeout, mission_mode, ground_truth_topic='/hl/p3/ground_truth/odom',
                 station_goals=(), arrival_tolerance_m=ARRIVAL_TOLERANCE_M,
                 arrival_yaw_tolerance_rad=ARRIVAL_YAW_TOLERANCE_RAD):
        super().__init__('p3_navigation_trial')
        self.output = pathlib.Path(output)
        self.output.parent.mkdir(parents=True, exist_ok=True)
        self.waypoints = waypoints
        self.runs = runs
        self.startup_timeout = startup_timeout
        self.goal_timeout = goal_timeout
        self.lidar_timeout = lidar_timeout
        self.mission_mode = mission_mode
        self.action_type = ExecuteMission if mission_mode else NavigateToPose
        self.wall_started = time.monotonic()
        self.ready_sim_ns = None
        self.active_sim_started_ns = None
        # P3 starts with Gazebo Sim 8's default attached state; later transitions are explicit.
        self.support_known = True
        self.support_attached = True
        self.policy_ready = False
        self.odom_ready = False
        self.lidar_ready = False
        self.lidar_messages = 0
        self.lidar_first_wall_s = None
        self.nav2_active = False
        self.nav2_state_future = None
        self.nav2_state_requested_at = None
        self.release_sent = False
        self.release_wall = None
        self.support_detached_sim_ns = None
        self.active_wall_started = None
        self.last_progress_wall = None
        self.goal_wall_started = None
        self.goal_sim_started = None
        self.run_index = 0
        self.waypoint_index = 0
        self.pending_goal = False
        self.finished = False
        self.result = 'running'
        self.goal_results = []
        self.station_goals = station_goals
        self.arrival_tolerance_m = arrival_tolerance_m
        self.arrival_yaw_tolerance_rad = arrival_yaw_tolerance_rad
        self.ground_truth_pose = None
        self.ground_truth_sim_ns = None
        self.succeeded_goal_ids = set()
        self.station_arrivals = []
        self.mission_pending = None
        action_name = '/hl/mission/execute' if mission_mode else '/navigate_to_pose'
        self.client = ActionClient(self, self.action_type, action_name)
        self.nav2_state_client = self.create_client(GetState, '/bt_navigator/get_state')
        self.create_subscription(TransitionEvent, '/bt_navigator/transition_event',
                                 self.on_nav2_transition, 10)
        self.release_pub = self.create_publisher(Empty, '/hl/p3/release_support', 1)
        self.create_subscription(String, '/hl/p3/support_state', self.on_support, 10)
        self.create_subscription(JointState, '/hl/policy/joint_targets', self.on_policy, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(PointCloud2, '/hl/navigation/points', self.on_lidar,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, ground_truth_topic, self.on_ground_truth, 10)
        if mission_mode:
            # The mission's own NavigateToPose goals: the k-th success is the k-th station goal.
            status_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                    durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                     self.on_nav2_status, status_qos)
        self.timer = self.create_timer(0.05, self.tick)

    def on_support(self, message):
        if message.data not in ('attached', 'detached'):
            self.get_logger().warning(f'Ignoring unknown Gazebo support state: {message.data!r}')
            return
        self.support_known = True
        self.support_attached = message.data == 'attached'
        if not self.support_attached and self.support_detached_sim_ns is None:
            self.support_detached_sim_ns = self.get_clock().now().nanoseconds

    def on_policy(self, _message):
        self.policy_ready = True

    def on_odom(self, _message):
        self.odom_ready = True

    def on_ground_truth(self, message):
        pose = message.pose.pose
        self.ground_truth_pose = (pose.position.x, pose.position.y, yaw_of(pose.orientation))
        self.ground_truth_sim_ns = self.get_clock().now().nanoseconds

    def current_ground_truth(self):
        """Return the ground-truth pose if it is fresh, else None."""
        if self.ground_truth_sim_ns is None:
            return None
        age_s = (self.get_clock().now().nanoseconds - self.ground_truth_sim_ns) * 1.0e-9
        return self.ground_truth_pose if age_s <= GROUND_TRUTH_MAX_AGE_S else None

    def check_arrival(self, goal):
        pose = self.current_ground_truth()
        if pose is None:
            return {'goal': list(goal), 'ground_truth': None, 'arrival_position_error_m': None,
                    'arrival_yaw_error_rad': None, 'arrived': None}
        return {'goal': list(goal), 'ground_truth': list(pose),
                **arrival(goal, pose, self.arrival_tolerance_m, self.arrival_yaw_tolerance_rad)}

    def on_nav2_status(self, message):
        for status in message.status_list:
            goal_id = bytes(status.goal_info.goal_id.uuid)
            if status.status != GoalStatus.STATUS_SUCCEEDED or goal_id in self.succeeded_goal_ids:
                continue
            self.succeeded_goal_ids.add(goal_id)
            index = len(self.station_arrivals)
            if index >= len(self.station_goals):
                self.get_logger().warning('More Nav2 successes than station goals in one run')
                continue
            self.station_arrivals.append(self.check_arrival(self.station_goals[index]))

    def on_lidar(self, _message):
        self.lidar_first_wall_s = first_message_time(
            self.lidar_first_wall_s, time.monotonic() - self.wall_started)
        self.lidar_ready = True
        self.lidar_messages += 1

    def on_nav2_transition(self, message):
        if message.goal_state.label == 'active':
            self.nav2_active = True

    def nav2_is_active(self):
        if self.nav2_active:
            return True
        if self.nav2_state_future is None:
            if self.nav2_state_client.service_is_ready():
                self.nav2_state_future = self.nav2_state_client.call_async(GetState.Request())
                self.nav2_state_requested_at = time.monotonic()
            return False
        if not self.nav2_state_future.done():
            if time.monotonic() - self.nav2_state_requested_at > 2.0:
                self.get_logger().warning('bt_navigator get_state timed out; retrying')
                self.nav2_state_future.cancel()
                self.nav2_state_future = None
                self.nav2_state_requested_at = None
            return False
        try:
            response = self.nav2_state_future.result()
        except Exception as error:
            self.get_logger().warning(f'Could not query bt_navigator lifecycle state: {error}')
            self.nav2_state_future = None
            self.nav2_state_requested_at = None
            return False
        self.nav2_state_future = None
        self.nav2_state_requested_at = None
        if response.current_state.label == 'active':
            self.nav2_active = True
            return True
        return False

    def fail(self, reason):
        self.result = reason
        self.finish()

    def finish(self):
        if self.finished:
            return
        self.finished = True
        now = self.get_clock().now().nanoseconds
        payload = {
            'result': self.result,
            'mode': 'mission' if self.mission_mode else 'direct_nav2',
            'runs_requested': self.runs,
            'runs_completed': self.run_index if self.result == 'complete' else self.run_index,
            'waypoints_per_run': 3 if self.mission_mode else len(self.waypoints),
            'active_sim_time_s': (max(0, now - self.active_sim_started_ns) * 1.0e-9)
            if self.active_sim_started_ns is not None else None,
            'support_ramp_sim_time_s': (max(
                0, self.support_detached_sim_ns - self.ready_sim_ns) * 1.0e-9)
            if self.support_detached_sim_ns is not None else None,
            'lidar_ready': self.lidar_ready,
            'lidar_messages': self.lidar_messages,
            'lidar_first_wall_s': self.lidar_first_wall_s,
            'lidar_timeout_s': self.lidar_timeout,
            'total_wall_time_s': time.monotonic() - self.wall_started,
            'active_wall_time_s': time.monotonic() - self.active_wall_started
            if self.active_wall_started is not None else None,
            'arrival_tolerance_m': self.arrival_tolerance_m,
            'arrival_yaw_tolerance_rad': self.arrival_yaw_tolerance_rad,
            'goal_results': self.goal_results,
        }
        self.output.write_text(json.dumps(payload, indent=2) + '\n')
        print('P3_NAVIGATION_DONE ' + json.dumps(payload), flush=True)
        self.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    def send_next_goal(self):
        if not self.client.server_is_ready():
            return
        if self.mission_mode:
            goal = ExecuteMission.Goal()
            goal.mission_id = f'p3_station_route_{self.run_index:02d}'
            goal.object_size.x = 0.1
            goal.object_size.y = 0.1
            goal.object_size.z = 0.1
            goal.target_pose.header.frame_id = 'map'
        else:
            x, y, yaw = self.waypoints[self.waypoint_index]
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.header.frame_id = 'map'
            goal.pose.pose.position.x = x
            goal.pose.pose.position.y = y
            goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
            goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.goal_wall_started = time.monotonic()
        self.goal_sim_started = self.get_clock().now().nanoseconds
        future = self.client.send_goal_async(goal)
        future.add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        try:
            handle = future.result()
        except Exception as error:
            self.fail(f'goal_send_error: {error}')
            return
        if not handle.accepted:
            self.fail('goal_rejected')
            return
        result = handle.get_result_async()
        result.add_done_callback(self.on_goal_result)

    def on_goal_result(self, future):
        try:
            wrapped = future.result()
        except Exception as error:
            self.fail(f'goal_result_error: {error}')
            return
        wall_s = time.monotonic() - self.goal_wall_started
        sim_s = max(0, self.get_clock().now().nanoseconds - self.goal_sim_started) * 1.0e-9
        result_success = (wrapped.result.success if self.mission_mode else True)
        reported_success = wrapped.status == GoalStatus.STATUS_SUCCEEDED and result_success
        entry = {
            'run': self.run_index,
            'waypoint': None if self.mission_mode else self.waypoint_index,
            'x_m': None if self.mission_mode else self.waypoints[self.waypoint_index][0],
            'y_m': None if self.mission_mode else self.waypoints[self.waypoint_index][1],
            'wall_time_s': wall_s,
            'sim_time_s': sim_s,
            'status': int(wrapped.status),
            'reported_success': reported_success,
            'failure_code': (wrapped.result.failure_code if self.mission_mode else
                             wrapped.result.error_code),
            'failure_reason': (wrapped.result.failure_reason if self.mission_mode else
                               wrapped.result.error_msg),
        }
        self.last_progress_wall = time.monotonic()
        self.goal_wall_started = None
        if self.mission_mode:
            # The status of the last station goal may arrive after the mission result.
            self.mission_pending = (entry, time.monotonic() + MISSION_ARRIVAL_WAIT_S)
            self.conclude_mission()
            return
        entry.update(self.check_arrival(self.waypoints[self.waypoint_index]))
        self.conclude_goal(entry)

    def conclude_mission(self, force=False):
        entry, deadline = self.mission_pending
        expected = len(self.station_goals)
        if entry['reported_success'] and len(self.station_arrivals) < expected and \
                not force and time.monotonic() < deadline:
            return
        self.mission_pending = None
        arrivals = self.station_arrivals
        self.station_arrivals = []
        entry['arrivals'] = arrivals
        if len(arrivals) < expected or any(item['arrived'] is None for item in arrivals):
            entry['arrived'] = None
        else:
            entry['arrived'] = all(item['arrived'] for item in arrivals)
        self.conclude_goal(entry)

    def conclude_goal(self, entry):
        entry['success'] = bool(entry['reported_success'] and entry['arrived'])
        self.goal_results.append(entry)
        self.pending_goal = False
        if not entry['reported_success']:
            self.fail('navigation_goal_failed')
            return
        if entry['arrived'] is None:
            self.fail('arrival_unverified')
            return
        if not entry['arrived']:
            self.fail('false_arrival')
            return
        if self.mission_mode:
            self.run_index += 1
            if self.run_index >= self.runs:
                self.result = 'complete'
                self.finish()
            return
        self.waypoint_index += 1
        if self.waypoint_index == len(self.waypoints):
            self.run_index += 1
            self.waypoint_index = 0
            if self.run_index >= self.runs:
                self.result = 'complete'
                self.finish()

    def tick(self):
        if self.finished:
            return
        if self.mission_pending is not None:
            self.conclude_mission()
            return
        wall_elapsed = time.monotonic() - self.wall_started
        if self.ready_sim_ns is None:
            if wall_elapsed > self.lidar_timeout and not self.lidar_ready:
                self.fail('lidar_timeout')
                return
            if self.support_known and self.support_attached and self.policy_ready and \
                    self.odom_ready and self.lidar_ready and self.nav2_is_active() and \
                    self.client.server_is_ready():
                self.ready_sim_ns = self.get_clock().now().nanoseconds
                print('P3_NAVIGATION_READY ' + json.dumps({
                    'startup_wall_s': wall_elapsed,
                    'lidar_first_wall_s': self.lidar_first_wall_s,
                    'sim_start_ns': self.ready_sim_ns,
                }), flush=True)
            elif wall_elapsed > self.startup_timeout:
                self.fail('startup_timeout')
            return
        sim_elapsed = (self.get_clock().now().nanoseconds - self.ready_sim_ns) * 1.0e-9
        if not self.release_sent:
            if sim_elapsed < 5.0:
                return
            self.release_pub.publish(Empty())
            self.release_sent = True
            self.release_wall = time.monotonic()
        if self.support_attached:
            self.release_pub.publish(Empty())
            if time.monotonic() - self.release_wall > 10.0:
                self.fail('support_release_timeout')
            return
        if self.active_wall_started is None:
            self.active_wall_started = time.monotonic()
            self.active_sim_started_ns = self.get_clock().now().nanoseconds
            self.last_progress_wall = self.active_wall_started
        if time.monotonic() - self.last_progress_wall > self.goal_timeout:
            self.fail('navigation_progress_timeout')
            return
        if self.goal_wall_started is not None and time.monotonic() - self.goal_wall_started > \
                self.goal_timeout:
            self.fail('goal_timeout')
            return
        goal_remains = self.run_index < self.runs if self.mission_mode else \
            self.waypoint_index < len(self.waypoints)
        if not self.pending_goal and goal_remains and \
                self.client.server_is_ready():
            self.pending_goal = True
            self.send_next_goal()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--waypoint', action='append', type=parse_waypoint,
                        help='map-frame goal x,y,yaw; repeat in course order')
    parser.add_argument('--mission', action='store_true',
                        help='send the no-box station BT through /hl/mission/execute')
    parser.add_argument('--runs', type=int, default=1)
    parser.add_argument('--output', type=pathlib.Path,
                        default=pathlib.Path('data/p3/navigation/trial.json'))
    parser.add_argument('--startup-timeout', type=float, default=120.0)
    parser.add_argument('--lidar-timeout', type=float, default=LIDAR_TIMEOUT_S)
    parser.add_argument('--goal-timeout', type=float, default=180.0)
    parser.add_argument('--ground-truth-topic', default='/hl/p3/ground_truth/odom',
                        help='world-frame Odometry of the simulator; the arrival check uses it')
    parser.add_argument('--arrival-tolerance-m', type=float, default=ARRIVAL_TOLERANCE_M)
    parser.add_argument('--arrival-yaw-tolerance-rad', type=float,
                        default=ARRIVAL_YAW_TOLERANCE_RAD)
    parser.add_argument('--station-record', type=pathlib.Path,
                        help='station record of the mission; default hl_gazebo p3_stations.yaml')
    parser.add_argument('--station-distance', type=float, default=0.5,
                        help='station_distance of the mission manager [m]')
    args, ros_args = parser.parse_known_args(argv)
    if args.runs < 1:
        parser.error('--runs must be positive')
    if args.mission and args.waypoint:
        parser.error('--mission uses the P3 station route and cannot take --waypoint')
    if args.arrival_tolerance_m <= 0.0 or args.arrival_yaw_tolerance_rad <= 0.0:
        parser.error('arrival tolerances must be positive')
    goals = ()
    if args.mission:
        record_path = args.station_record or pathlib.Path(
            get_package_share_directory('hl_gazebo')) / 'config' / 'p3_stations.yaml'
        goals = station_goals(yaml.safe_load(record_path.read_text()), args.station_distance)
    rclpy.init(args=ros_args)
    node = NavigationTrial(args.output, tuple(args.waypoint or (() if args.mission else
                                                                DEFAULT_COURSE)), args.runs,
                           args.startup_timeout, args.goal_timeout, args.lidar_timeout,
                           args.mission, args.ground_truth_topic, goals,
                           args.arrival_tolerance_m, args.arrival_yaw_tolerance_rad)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.fail('interrupted')
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
    return 0 if node.result == 'complete' else 1


if __name__ == '__main__':
    sys.exit(main())
