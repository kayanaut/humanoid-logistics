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

"""Latched P1 E-stop and controller/joint-state watchdog."""

import signal
import threading
import time

from controller_manager_msgs.srv import ListControllers, SwitchController
from hl_msgs.msg import MissionEvent
from hl_msgs.srv import SetEStop
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

TRAJECTORY = 'upper_body_trajectory_controller'
FREEZE = ['arms_freeze_controller', 'waist_yaw_freeze_controller']


class SafetySupervisor(Node):

    def __init__(self):
        super().__init__('hl_safety_supervisor')
        self.declare_parameter('watchdog_period', 0.5)
        self.declare_parameter('joint_state_timeout', 1.5)
        self.declare_parameter('startup_grace', 10.0)
        self.period = float(self.get_parameter('watchdog_period').value)
        self.joint_timeout = float(self.get_parameter('joint_state_timeout').value)
        self.startup_grace = float(self.get_parameter('startup_grace').value)
        self.group = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.estop_pub = self.create_publisher(Bool, '/hl/safety/estop', latched)
        self.event_pub = self.create_publisher(MissionEvent, '/hl/events', 20)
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
        self.create_subscription(JointState, '/joint_states', self._on_joint_state, 10,
                                 callback_group=self.group)
        self.last_joint_state = None
        self.started = time.monotonic()
        self.estop = False
        self.reason = ''
        self._watchdog_future = None
        self._watchdog_started = None
        self._switching = False
        self.timer = self.create_timer(self.period, self._watchdog, callback_group=self.group)
        self.estop_pub.publish(Bool(data=False))

    def _on_joint_state(self, _msg):
        self.last_joint_state = time.monotonic()

    def _event(self, severity, name, detail):
        event = MissionEvent()
        event.header.stamp = self.get_clock().now().to_msg()
        event.mission_id = ''
        event.name = name
        event.severity = severity
        event.detail = detail
        self.event_pub.publish(event)

    def _publish_state(self):
        self.estop_pub.publish(Bool(data=self.estop))

    def _watchdog(self):
        now = time.monotonic()
        if self.estop or self._switching or now - self.started < self.startup_grace:
            return
        if self.last_joint_state is not None and now - self.last_joint_state > self.joint_timeout:
            self._engage('joint_states stale: controller_manager or hardware loop stalled')
            return
        if self._watchdog_future is not None:
            if self._watchdog_future.done():
                response = self._watchdog_future.result()
                self._watchdog_future = None
                self._watchdog_started = None
                if response is None:
                    self._engage('controller_manager list_controllers returned no response')
                    return
                names = {controller.name: controller.state for controller in response.controller}
                if names.get('legs_freeze_controller') != 'active':
                    self._engage('legs_freeze_controller is not active')
                    return
                if not any(names.get(name) == 'active' for name in [TRAJECTORY, *FREEZE]):
                    self._engage('no active upper-body controller')
                    return
            elif now - self._watchdog_started > self.joint_timeout:
                self._watchdog_future = None
                self._engage('controller_manager watchdog request timed out')
            return
        if self.list_client.service_is_ready():
            self._watchdog_started = now
            self._watchdog_future = self.list_client.call_async(ListControllers.Request())
        elif now - self.started >= self.startup_grace:
            self._engage('controller_manager list_controllers service is unavailable')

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
                activate = [name for name in FREEZE if states.get(name) != 'active']
                deactivate = [name for name in [TRAJECTORY, *FREEZE]
                              if name not in activate and states.get(name) == 'active'
                              and name == TRAJECTORY]
                if not activate and not deactivate:
                    self._switching = False
                    return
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
            self._switching = False
            try:
                response = done.result()
                if response is None or not response.ok:
                    self.get_logger().error(
                        'controller_manager refused the freeze controller switch')
            except Exception as error:  # noqa: BLE001
                self.get_logger().error(f'freeze controller switch failed: {error}')

        future.add_done_callback(finish_list)

    def _engage(self, reason):
        if self.estop:
            return
        self.estop = True
        self.reason = reason
        self._publish_state()
        self._event(MissionEvent.ERROR, 'ESTOP_ENGAGED', reason)
        self.get_logger().error(f'E-stop engaged: {reason}')
        try:
            self._switch_to_freeze()
        except Exception as error:  # noqa: BLE001
            self.get_logger().fatal(f'E-stop is latched but arms could not be frozen: {error}')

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
        if request.engaged:
            response.accepted = False
            response.engaged = self.estop
            response.message = 'reset request must set engaged=false'
            return response
        if self._watchdog_future is not None:
            response.accepted = False
            response.engaged = self.estop
            response.message = 'controller_manager watchdog has not recovered'
            return response
        if (self.last_joint_state is None or
                time.monotonic() - self.last_joint_state > self.joint_timeout):
            response.accepted = False
            response.engaged = self.estop
            response.message = 'joint_states are not fresh'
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


def main():
    # Finish the current callback before SIGINT tears down the ROS context.
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGTERM)
    node = SafetySupervisor()
    executor = rclpy.get_global_executor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not stop.is_set():
            executor.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    except RuntimeError as error:
        if rclpy.ok():
            raise
        node.get_logger().debug(f'ignoring executor shutdown race: {error}')
    finally:
        node.timer.cancel()
        if node._watchdog_future is not None and not node._watchdog_future.done():
            node._watchdog_future.cancel()
        executor.remove_node(node)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
