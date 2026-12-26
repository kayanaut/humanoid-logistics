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
Run one delivery mission with the walking robot and record what happened at each step.

The launch must run sim.launch.py with locomotion_mode:=dynamic, a delivery scenario,
mission_stack:=true and navigation:=true. The script waits for the policy and Nav2, releases the
start support, sends the mission goal and writes a JSON report. At each step the report holds the
robot's true pose from the simulator and the pose that the robot believes.

Nav2 sometimes aborts its bring-up, because one answer of a server gets lost. The script then
brings the remaining servers up once, before the mission starts, and notes this in the report.
"""

import argparse
import json
import math
import pathlib
import sys
import time

from action_msgs.msg import GoalStatus
from hl_msgs.action import ExecuteMission
from hl_msgs.msg import MissionEvent
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState, PointCloud2
from std_msgs.msg import Empty, String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

FALLEN_PELVIS_M = 0.4          # m, a lower pelvis means that the robot fell
SETTLE_S = 5.0                 # s of simulation time before and after the support release
NAV2_BRINGUP_S = 90.0          # s of wall time; a healthy bring-up takes far less
# The transitions that lead to an active server, in the order in which Nav2 makes them.
BRINGUP = (('unconfigured', Transition.TRANSITION_CONFIGURE),
           ('inactive', Transition.TRANSITION_ACTIVATE))


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class DeliveryTrial(Node):

    def __init__(self):
        super().__init__('p4_delivery_trial')
        self.scenario = None
        self.robot = None            # (x, y, yaw) of the pelvis, from the simulator
        self.pelvis_z = None
        self.lowest_pelvis = math.inf
        self.walked = 0.0            # m, along the true path of the pelvis, after the release
        self.box = None              # (x, y, z, yaw) from the simulator
        self.policy_ready = False
        self.lidar_ready = False
        self.attached = True
        self.arms = None
        self.steps = []
        self.events = []
        self.pushes = []             # times at which the stop brake pushed
        self.nav2_completed = []     # Nav2 servers that this script had to bring up
        latched = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/hl/sim/scenario', self.on_scenario, latched)
        self.create_subscription(MissionEvent, '/hl/events', self.on_event, latched)
        self.create_subscription(String, '/hl/manipulation/arms', self.on_arms, latched)
        self.create_subscription(String, '/hl/cmd_vel_source', self.on_source, latched)
        self.create_subscription(TFMessage, '/hl/sim/ground_truth/robot_pose', self.on_robot, 10)
        self.create_subscription(TFMessage, '/hl/sim/ground_truth/poses', self.on_poses, 10)
        self.create_subscription(JointState, '/hl/policy/joint_targets', self.on_policy, 10)
        self.create_subscription(PointCloud2, '/hl/navigation/points', self.on_lidar,
                                 qos_profile_sensor_data)
        self.create_subscription(String, '/hl/p3/support_state', self.on_support, 10)
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.release_pub = self.create_publisher(Empty, '/hl/p3/release_support', 1)
        self.nav2_state = self.create_client(GetState, '/bt_navigator/get_state')
        self.mission = ActionClient(self, ExecuteMission, '/hl/mission/execute')

    def on_scenario(self, message):
        self.scenario = yaml.safe_load(message.data)

    def on_event(self, message):
        self.events.append({'sim_s': self.now(), 'severity': int(message.severity),
                            'name': message.name, 'detail': message.detail})

    def on_source(self, message):
        if message.data == 'brake':
            self.pushes.append(self.now())

    def on_arms(self, message):
        self.arms = message.data

    def on_robot(self, message):
        for transform in message.transforms:
            if transform.child_frame_id == 'g1':
                pose = transform.transform
                if not self.attached and self.robot:
                    self.walked += math.dist(self.robot[:2], (pose.translation.x,
                                                              pose.translation.y))
                self.robot = (pose.translation.x, pose.translation.y, yaw_of(pose.rotation))
                self.pelvis_z = pose.translation.z
                if not self.attached:
                    self.lowest_pelvis = min(self.lowest_pelvis, self.pelvis_z)

    def believed(self):
        """Return where the robot thinks that it stands: (x, y, yaw) in the map, or None."""
        try:
            pose = self.tf_buffer.lookup_transform('map', 'base_footprint', Time()).transform
        except TransformException:
            return None
        return pose.translation.x, pose.translation.y, yaw_of(pose.rotation)

    def on_poses(self, message):
        name = self.scenario['box']['name'] if self.scenario else 'box'
        for transform in message.transforms:
            if transform.child_frame_id == name:
                t = transform.transform.translation
                self.box = (t.x, t.y, t.z, yaw_of(transform.transform.rotation))

    def on_policy(self, _message):
        self.policy_ready = True

    def on_lidar(self, _message):
        self.lidar_ready = True

    def on_support(self, message):
        self.attached = message.data != 'detached'

    def now(self):
        return round(self.get_clock().now().nanoseconds * 1.0e-9, 2)

    def snapshot(self):
        return {'sim_s': self.now(), 'robot': rounded(self.robot),
                'believed': rounded(self.believed()), 'box': rounded(self.box),
                'pelvis_z': round(self.pelvis_z, 3), 'arms': self.arms}

    def on_feedback(self, message):
        feedback = message.feedback
        last = self.steps[-1] if self.steps else None
        current = (feedback.current_step, feedback.message)
        if last is None or (last['step'], last['message']) != current:
            entry = {'step': feedback.current_step, 'message': feedback.message,
                     **self.snapshot()}
            self.steps.append(entry)
            print('P4_DELIVERY_STEP ' + json.dumps(entry), flush=True)

    def spin_until(self, condition, wall_timeout, what):
        deadline = time.monotonic() + wall_timeout
        while not condition():
            if time.monotonic() > deadline:
                raise TimeoutError(what)
            rclpy.spin_once(self, timeout_sec=0.1)

    def wait(self, sim_s):
        end = self.now() + sim_s
        self.spin_until(lambda: self.now() >= end, 10.0 * sim_s + 30.0, 'the simulation stalled')

    def call(self, service_type, name, request):
        """Call a service once; return its response, or None without one."""
        client = self.create_client(service_type, name)
        try:
            if not client.wait_for_service(timeout_sec=5.0):
                return None
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
            return future.result() if future.done() else None
        finally:
            self.destroy_client(client)

    def finish_nav2_bringup(self):
        """Configure and activate the Nav2 servers that an aborted bring-up left behind."""
        answer = self.call(GetParameters, '/lifecycle_manager_navigation/get_parameters',
                           GetParameters.Request(names=['node_names']))
        names = list(answer.values[0].string_array_value) if answer else []
        for from_state, transition in BRINGUP:
            for name in names:
                state = self.call(GetState, f'/{name}/get_state', GetState.Request())
                if state and state.current_state.label == from_state:
                    self.call(ChangeState, f'/{name}/change_state',
                              ChangeState.Request(transition=Transition(id=transition)))
                    self.nav2_completed.append(f'{name}:{from_state}')

    def nav2_active(self):
        if not self.nav2_state.service_is_ready():
            return False
        future = self.nav2_state.call_async(GetState.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        return future.done() and future.result().current_state.label == 'active'

    def start(self, timeout):
        """Release the start support once everything that the mission needs is up."""
        def ready():
            return (self.policy_ready and self.lidar_ready and self.scenario and self.robot and
                    self.box and self.mission.server_is_ready())

        self.spin_until(ready, timeout, 'the mission stack did not come up')
        try:
            self.spin_until(self.nav2_active, NAV2_BRINGUP_S, 'Nav2 did not become active')
        except TimeoutError:
            self.finish_nav2_bringup()
            self.spin_until(self.nav2_active, timeout, 'Nav2 did not become active')
        self.wait(SETTLE_S)

        def released():
            if self.attached:
                self.release_pub.publish(Empty())
            return not self.attached

        self.spin_until(released, 30.0, 'the start support did not detach')
        self.wait(SETTLE_S)

    def run(self, mission_id, object_source, mission_timeout, grasp_mode='assisted'):
        """Send the mission and return its result; stop it when the robot falls."""
        goal = ExecuteMission.Goal(mission_id=mission_id, grasp_mode=grasp_mode,
                                   object_source=object_source)
        sent = self.mission.send_goal_async(goal, feedback_callback=self.on_feedback)
        rclpy.spin_until_future_complete(self, sent, timeout_sec=30.0)
        if not sent.done() or not sent.result().accepted:
            raise RuntimeError('the mission manager rejected the goal')
        result = sent.result().get_result_async()
        end = self.now() + mission_timeout
        while not result.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            fallen = self.pelvis_z < FALLEN_PELVIS_M
            if fallen or self.now() > end:
                cancel = sent.result().cancel_goal_async()
                rclpy.spin_until_future_complete(self, cancel, timeout_sec=10.0)
                return {'success': False, 'failure_code': 'FELL' if fallen else 'TIMEOUT'}
        wrapped = result.result()
        return {'success': (wrapped.status == GoalStatus.STATUS_SUCCEEDED and
                            wrapped.result.success),
                'failure_code': wrapped.result.failure_code,
                'failure_reason': wrapped.result.failure_reason,
                'duration_s': round(wrapped.result.duration_s, 1)}


def rounded(values):
    return None if values is None else [round(value, 3) for value in values]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=pathlib.Path, required=True)
    parser.add_argument('--startup-timeout', type=float, default=180.0, help='s of wall time')
    parser.add_argument('--mission-timeout', type=float, default=900.0,
                        help='s of simulation time')
    parser.add_argument('--object-source', choices=('sim_ground_truth', 'fiducial'),
                        default='sim_ground_truth', help='as in the launch')
    parser.add_argument('--grasp-mode', choices=('assisted', 'physics'), default='assisted',
                        help='as in the launch')
    args, ros_args = parser.parse_known_args(argv)
    rclpy.init(args=ros_args)
    node = DeliveryTrial()
    report = {'object_source': args.object_source, 'grasp_mode': args.grasp_mode,
              'result': {'success': False, 'failure_code': 'STARTUP'}}
    try:
        node.start(args.startup_timeout)
        report['result'] = node.run('p4_walking_delivery', args.object_source,
                                    args.mission_timeout, args.grasp_mode)
        node.wait(3.0)
    except (TimeoutError, RuntimeError) as error:
        report['result']['failure_reason'] = str(error)
    except (KeyboardInterrupt, ExternalShutdownException):
        report['result'] = {'success': False, 'failure_code': 'INTERRUPTED'}
    finally:
        scenario = node.scenario or {}
        report.update({
            'seed': scenario.get('seed'), 'box': scenario.get('box'),
            'slot_pose': scenario.get('slot_pose'), 'box_at_end': rounded(node.box),
            'robot_at_end': rounded(node.robot),
            'lowest_pelvis_m': None if math.isinf(node.lowest_pelvis)
            else round(node.lowest_pelvis, 3),
            'brake_pushes_sim_s': node.pushes, 'nav2_completed_by_trial': node.nav2_completed,
            'walked_m': round(node.walked, 2),
            'steps': node.steps, 'events': node.events})
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=1) + '\n')
        print('P4_DELIVERY_DONE ' + json.dumps(report['result']), flush=True)
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
    return 0 if report['result']['success'] else 1


if __name__ == '__main__':
    sys.exit(main())
