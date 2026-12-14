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
Latched P1 E-stop and controller/joint-state watchdog (safety tier T2).

The decisions live in hl_safety.watchdog; this node wires them to ROS. An engaged stop hands
the upper body to the freeze controllers in one STRICT switch, and retries the switch on every
watchdog tick until list_controllers confirms the freeze set owns the arms.
"""

import signal
import threading
import time

from controller_manager_msgs.srv import ListControllers, SwitchController
from hl_msgs.msg import MissionEvent
from hl_msgs.srv import SetEStop
from hl_safety.watchdog import controller_fault, freeze_switch, is_frozen, Watchdog
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool


class SafetySupervisor(Node):

    def __init__(self):
        super().__init__('hl_safety_supervisor')
        self.declare_parameter('watchdog_period', 0.5)
        self.declare_parameter('joint_state_timeout', 1.5)
        self.declare_parameter('startup_grace', 10.0)
        self.period = float(self.get_parameter('watchdog_period').value)
        self.watchdog = Watchdog(time.monotonic(),
                                 float(self.get_parameter('joint_state_timeout').value),
                                 float(self.get_parameter('startup_grace').value))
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
        self.estop = False
        self.frozen = False
        self.reason = ''
        self._watchdog_future = None
        self._switching = False
        self.timer = self.create_timer(self.period, self._watchdog, callback_group=self.group)
        self.estop_pub.publish(Bool(data=False))

    def _on_joint_state(self, _msg):
        self.watchdog.joint_state(time.monotonic())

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
        if self._switching:
            return
        if self.estop:
            if not self.frozen:
                self._try_freeze()
            return
        now = time.monotonic()
        future = self._watchdog_future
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
            fault = controller_fault(states)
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
        blocker = self.watchdog.reset_blocker(time.monotonic(),
                                              self._watchdog_future is not None)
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
