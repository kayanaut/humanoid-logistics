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
"""The supervisor node: an operator can always clear the stop lock, and lost heartbeats count."""

import importlib.util
import pathlib
import time

from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers, SwitchController
from hl_msgs.msg import MissionStatus
from hl_msgs.srv import SetEStop
from hl_safety.watchdog import CAMERA, FREEZE, LEGS, LIDAR, TRAJECTORY
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, PointCloud2
from std_msgs.msg import Header

SCRIPT = pathlib.Path(__file__).resolve().parent.parent / 'scripts' / 'safety_supervisor.py'
SPEC = importlib.util.spec_from_file_location('safety_supervisor', SCRIPT)
safety_supervisor = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(safety_supervisor)


class ControllerManager(Node):
    """Answer the two controller_manager services, and publish joint states."""

    def __init__(self):
        super().__init__('fake_controller_manager')
        self.states = {LEGS: 'active', TRAJECTORY: 'active',
                       **{name: 'inactive' for name in FREEZE}}
        self.create_service(ListControllers, '/controller_manager/list_controllers', self._list)
        self.create_service(SwitchController, '/controller_manager/switch_controller',
                            self._switch)
        self.joints = self.create_publisher(JointState, '/joint_states', 10)
        self.create_timer(0.02, lambda: self.joints.publish(JointState()))
        self.mission = self.create_publisher(MissionStatus, '/hl/mission/status', 10)
        self.camera = self.create_publisher(Header, '/hl/perception/alive',
                                            qos_profile_sensor_data)
        self.lidar = self.create_publisher(PointCloud2, '/hl/navigation/points',
                                           qos_profile_sensor_data)

    def _list(self, _request, response):
        response.controller = [ControllerState(name=name, state=state)
                               for name, state in self.states.items()]
        return response

    def _switch(self, request, response):
        self.states.update({name: 'active' for name in request.activate_controllers})
        self.states.update({name: 'inactive' for name in request.deactivate_controllers})
        response.ok = True
        return response


@pytest.fixture
def stack():
    rclpy.init()
    executor = SingleThreadedExecutor()
    manager = ControllerManager()
    supervisor = safety_supervisor.SafetySupervisor(parameter_overrides=[
        Parameter('watchdog_period', value=0.1), Parameter('startup_grace', value=0.2)])
    for node in (manager, supervisor):
        executor.add_node(node)

    def spin_until(condition, timeout=5.0):
        end = time.monotonic() + timeout
        while not condition() and time.monotonic() < end:
            executor.spin_once(timeout_sec=0.01)
        return condition()

    supervisor.manager = manager
    yield supervisor, spin_until
    for node in (manager, supervisor):
        node.destroy_node()
    rclpy.shutdown()


def reset(supervisor):
    return supervisor._reset(SetEStop.Request(engaged=False), SetEStop.Response())


@pytest.mark.parametrize('pending', [False, True])
def test_reset_works_with_and_without_a_pending_controller_check(stack, pending):
    """Seen on 2026-12-16: a check in flight at the stop refused every later reset."""
    supervisor, spin_until = stack
    assert spin_until(lambda: (supervisor._watchdog_future is not None) == pending and
                      not supervisor.watchdog.in_grace(time.monotonic()))
    supervisor._set_estop(SetEStop.Request(engaged=True, reason='test'), SetEStop.Response())
    assert spin_until(lambda: supervisor.frozen)
    assert spin_until(lambda: reset(supervisor).accepted or not supervisor.estop, 2.0), \
        reset(supervisor).message
    assert not supervisor.estop


def test_a_mission_manager_that_dies_stops_the_robot(stack):
    supervisor, spin_until = stack
    supervisor.manager.mission.publish(MissionStatus(state=MissionStatus.RUNNING))
    assert spin_until(lambda: supervisor.frozen)
    assert 'mission manager' in supervisor.reason
    # The operator can clear the lock, although the manager stays dead.
    assert spin_until(lambda: reset(supervisor).accepted or not supervisor.estop, 2.0)
    assert not spin_until(lambda: supervisor.estop, 2.0)


def test_lost_perception_is_reported(stack):
    supervisor, spin_until = stack
    supervisor.manager.camera.publish(Header())
    supervisor.manager.lidar.publish(PointCloud2())
    assert spin_until(lambda: supervisor.watchdog.lost == {CAMERA, LIDAR})
    assert not supervisor.estop
