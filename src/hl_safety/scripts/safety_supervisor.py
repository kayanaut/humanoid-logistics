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
Latched E-stop and watchdogs (safety tier T2).

The decisions live in hl_safety.watchdog; this node wires them to ROS. An engaged stop hands
the upper body to the freeze controllers in one STRICT switch, and retries the switch on every
watchdog tick until list_controllers confirms the freeze set owns the arms. The base needs no
switch: hl_planar_base_controller reads the same latched topic and stops within its limits.

Heartbeats: /joint_states, /odom, the mission status during a mission, the camera detector and the
LiDAR cloud. hl_safety.watchdog says which loss latches the stop and which is only reported.

The node does not use simulated time: following /clock at 1 kHz kept it busy for 0.9 of a CPU
core. The limits are wall time anyway, and the events take the stamp of the last joint states.
"""

import time

from builtin_interfaces.msg import Time
from controller_manager_msgs.srv import ListControllers, SwitchController
from hl_common.node_main import run
from hl_msgs.msg import MissionEvent, MissionStatus
from hl_msgs.srv import SetEStop
from hl_safety.watchdog import (CAMERA, controller_fault, freeze_switch, is_frozen, LIDAR, MISSION,
                                ODOMETRY, Watchdog)
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, qos_profile_sensor_data, QoSProfile,
                       ReliabilityPolicy)
from sensor_msgs.msg import JointState, PointCloud2
from std_msgs.msg import Bool, Header

MISSION_RUNS = (MissionStatus.RUNNING, MissionStatus.PAUSED, MissionStatus.RECOVERING)


class SafetySupervisor(Node):

    def __init__(self, **kwargs):
        super().__init__('hl_safety_supervisor', **kwargs)
        self.declare_parameter('watchdog_period', 0.5)
        self.declare_parameter('joint_state_timeout', 1.5)
        self.declare_parameter('startup_grace', 10.0)
        self.declare_parameter('locomotion_mode', 'pinned')
        self.planar = self.get_parameter('locomotion_mode').value == 'planar'
        self.walking = self.get_parameter('locomotion_mode').value == 'dynamic'
        self.period = float(self.get_parameter('watchdog_period').value)
        self.watchdog = Watchdog(time.monotonic(),
                                 float(self.get_parameter('joint_state_timeout').value),
                                 float(self.get_parameter('startup_grace').value))
        self.group = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.estop_pub = self.create_publisher(Bool, '/hl/safety/estop', latched)
        # Transient local, like the mission manager: the recorder may connect late.
        self.event_pub = self.create_publisher(MissionEvent, '/hl/events', QoSProfile(
            depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE))
        self.list_client = self.create_client(ListControllers,
                                              '/controller_manager/list_controllers',
                                              callback_group=self.group)
        self.switch_client = self.create_client(SwitchController,
                                                '/controller_manager/switch_controller',
                                                callback_group=self.group)
        self.estop_service = self.create_service(SetEStop, '/hl/safety/set_estop',
                                                 self._set_estop, callback_group=self.group)
        self.reset_service = self.create_service(SetEStop, '/hl/safety/reset', self._reset,
                                                 callback_group=self.group)
        self.stamp = Time()      # simulation time of the last joint states
        self.create_subscription(JointState, '/joint_states', self._on_joint_state, 10,
                                 callback_group=self.group)
        self.base_speed = 0.0
        if self.planar:
            self.create_subscription(Odometry, '/odom', self._on_odometry, 1,
                                     callback_group=self.group)
        self.create_subscription(MissionStatus, '/hl/mission/status', self._on_mission, 10,
                                 callback_group=self.group)
        # Only the arrival counts, so these messages stay serialized.
        for kind, topic, name in ((Header, '/hl/perception/alive', CAMERA),
                                  (PointCloud2, '/hl/navigation/points', LIDAR)):
            self.create_subscription(
                kind, topic, lambda _msg, name=name: self.watchdog.beat(name, time.monotonic()),
                qos_profile_sensor_data, callback_group=self.group, raw=True)
        self.estop = False
        self.frozen = False
        self.reason = ''
        self._watchdog_future = None
        self._switching = False
        self.timer = self.create_timer(self.period, self._watchdog, callback_group=self.group)
        self.estop_pub.publish(Bool(data=False))

    def _on_joint_state(self, msg):
        self.stamp = msg.header.stamp
        self.watchdog.joint_state(time.monotonic())

    def _on_odometry(self, msg):
        self.watchdog.beat(ODOMETRY, time.monotonic())
        twist = msg.twist.twist
        self.base_speed = max(abs(twist.linear.x), abs(twist.linear.y), abs(twist.angular.z))

    def _on_mission(self, msg):
        if msg.state in MISSION_RUNS:
            self.watchdog.beat(MISSION, time.monotonic())
        else:
            self.watchdog.forget(MISSION)

    def _event(self, severity, name, detail):
        event = MissionEvent()
        event.header.stamp = self.stamp
        event.mission_id = ''
        event.name = name
        event.severity = severity
        event.detail = detail
        self.event_pub.publish(event)

    def _publish_state(self):
        self.estop_pub.publish(Bool(data=self.estop))

    def _watchdog(self):
        if self._switching:
            return
        now = time.monotonic()
        for name, lost in self.watchdog.changes(now):
            self._event(MissionEvent.WARNING if lost else MissionEvent.INFO,
                        'PERCEPTION_LOST' if lost else 'PERCEPTION_RESTORED', name)
            self.get_logger().warning(f'{name}: {"no data" if lost else "data again"}')
        future = self._watchdog_future
        if self.estop:
            # A check may be in flight when the stop engages. Finish it here, or it would count as
            # pending forever and block every reset.
            action = self.watchdog.poll_latched(now, None if future is None else future.done())
            if action == 'clear':
                self._watchdog_future = None
                self.watchdog.request_finished()
            elif action == 'request' and self.list_client.service_is_ready():
                self._watchdog_future = self.list_client.call_async(ListControllers.Request())
            if not self.frozen:
                self._try_freeze()
            return
        action, reason = self.watchdog.poll(now, None if future is None else future.done(),
                                            self.list_client.service_is_ready())
        if action == 'engage':
            self._watchdog_future = None
            self._engage(reason)
        elif action == 'request':
            self._watchdog_future = self.list_client.call_async(ListControllers.Request())
        elif future is not None and future.done():
            self._watchdog_future = None
            self.watchdog.request_finished()
            response = future.result()
            states = None if response is None else {
                controller.name: controller.state for controller in response.controller}
            fault = controller_fault(states, self.planar, self.walking)
            if fault:
                self._engage(fault)

    def _try_freeze(self):
        try:
            self._switch_to_freeze()
        except Exception as error:  # noqa: BLE001
            self.get_logger().error(
                f'E-stop is latched but arms are not frozen yet, retrying: {error}')

    def _switch_to_freeze(self):
        if not self.list_client.service_is_ready() or not self.switch_client.service_is_ready():
            raise RuntimeError('controller_manager services are unavailable')
        future = self.list_client.call_async(ListControllers.Request())
        self._switching = True

        def finish_list(done):
            try:
                response = done.result()
                if response is None:
                    raise RuntimeError('controller_manager list_controllers returned no response')
                states = {c.name: c.state for c in response.controller}
                if is_frozen(states):
                    self._frozen()
                    return
                activate, deactivate = freeze_switch(states)
                request = SwitchController.Request()
                request.activate_controllers = activate
                request.deactivate_controllers = deactivate
                request.strictness = SwitchController.Request.STRICT
                request.timeout.sec = 5
                switch_future = self.switch_client.call_async(request)
                switch_future.add_done_callback(finish_switch)
            except Exception as error:  # noqa: BLE001
                self._switching = False
                self.get_logger().error(f'failed to inspect controllers for E-stop: {error}')

        def finish_switch(done):
            try:
                response = done.result()
                if response is None or not response.ok:
                    self._switching = False
                    self.get_logger().error(
                        'controller_manager refused the freeze controller switch; retrying')
                    return
                self._frozen()
            except Exception as error:  # noqa: BLE001
                self._switching = False
                self.get_logger().error(f'freeze controller switch failed: {error}')

        future.add_done_callback(finish_list)

    def _frozen(self):
        self._switching = False
        if not self.frozen:
            self.frozen = True
            self._event(MissionEvent.INFO, 'ESTOP_ARMS_FROZEN', self.reason)
            self.get_logger().info('E-stop: freeze controllers own the upper body')

    def _engage(self, reason):
        if self.estop:
            return
        self.estop = True
        self.frozen = False
        self.reason = reason
        self.watchdog.forget(MISSION)     # until its next beat: a dead manager stays silent
        self._publish_state()
        self._event(MissionEvent.ERROR, 'ESTOP_ENGAGED', reason)
        self.get_logger().error(f'E-stop engaged: {reason}')
        self._try_freeze()

    def _set_estop(self, request, response):
        if not request.engaged:
            response.accepted = False
            response.engaged = self.estop
            response.message = 'use /hl/safety/reset to clear the latched stop lock'
            return response
        self._engage(request.reason or 'operator E-stop request')
        response.accepted = True
        response.engaged = True
        response.message = self.reason
        return response

    def _reset(self, request, response):
        response.engaged = self.estop
        if request.engaged:
            response.accepted = False
            response.message = 'reset request must set engaged=false'
            return response
        blocker = self.watchdog.reset_blocker(
            time.monotonic(), self._watchdog_future is not None, self.base_speed)
        if blocker is None and self.estop and not self.frozen:
            blocker = 'arms are not frozen yet'
        if blocker:
            response.accepted = False
            response.message = blocker
            return response
        self.estop = False
        old_reason = self.reason
        self.reason = ''
        self._publish_state()
        self._event(MissionEvent.INFO, 'ESTOP_RESET', old_reason)
        response.accepted = True
        response.engaged = False
        response.message = 'stop lock cleared; freeze controllers remain active'
        return response

    def destroy_node(self):
        self.timer.cancel()
        if self._watchdog_future is not None and not self._watchdog_future.done():
            self._watchdog_future.cancel()
        super().destroy_node()


if __name__ == '__main__':
    run(SafetySupervisor)
