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
"""Helpers shared by the simulator tests of hl_bringup (ctest label 'simulator')."""

import os
import pathlib
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers, SwitchController
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
import yaml

CM = '/controller_manager'


def share(package):
    return pathlib.Path(get_package_share_directory(package))


def actuators():
    return yaml.safe_load(
        (share('hl_description') / 'config' / 'joint_actuators.yaml').read_text())['joints']


def stand_posture():
    postures = yaml.safe_load(
        (share('hl_description') / 'config' / 'postures.yaml').read_text())['postures']
    return {name: postures['stand'].get(name, 0.0) for name in actuators()}


def activation_sets(mode='pinned'):
    return yaml.safe_load(
        (share('hl_control') / 'config' / 'activation_sets.yaml').read_text())[mode]


def include_sim(**arguments):
    """Include hl_bringup/sim.launch.py, headless and without Foxglove unless overridden."""
    defaults = {'headless': 'true', 'foxglove': 'false', 'record': 'false'}
    defaults.update({k: str(v).lower() if isinstance(v, bool) else str(v)
                     for k, v in arguments.items()})
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share('hl_bringup') / 'launch' / 'sim.launch.py')),
        launch_arguments=defaults.items())


def evidence_dir(name):
    """Directory for the evidence files of a test (kept after the run)."""
    base = pathlib.Path(os.environ.get('HL_EVIDENCE_DIR', pathlib.Path.cwd() / 'evidence'))
    path = base / name
    path.mkdir(parents=True, exist_ok=True)
    return path


class SimClient:
    """An rclpy node on simulation time with the controller_manager services and joint states."""

    def __init__(self, name):
        self.node = Node(name, parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.list_client = self.node.create_client(ListControllers, f'{CM}/list_controllers')
        self.switch_client = self.node.create_client(SwitchController,
                                                     f'{CM}/switch_controller')
        self.joint_states = []
        self.record = False
        self.latest = None
        self.node.create_subscription(JointState, '/joint_states', self._on_joint_state, 100)

    def _on_joint_state(self, msg):
        self.latest = msg
        if self.record:
            self.joint_states.append(msg)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=min(0.05, max(0.0, end - time.monotonic())))

    def spin_until(self, condition, timeout, period=0.05):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if condition():
                return True
            rclpy.spin_once(self.node, timeout_sec=period)
        return condition()

    def sim_now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def spin_sim(self, seconds, wall_timeout=None):
        """Spin until the given number of seconds of simulation time have passed."""
        start = self.sim_now()
        wall_timeout = wall_timeout or 10 * seconds + 30
        ok = self.spin_until(lambda: self.sim_now() - start >= seconds, wall_timeout, 0.01)
        if not ok:
            raise TimeoutError(f'{seconds} s of simulation time did not pass in {wall_timeout} s')

    def call(self, client, request, timeout=30.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError(f'service {client.srv_name} not available')
        future = client.call_async(request)
        if not self.spin_until(future.done, timeout):
            raise TimeoutError(f'service {client.srv_name} did not answer')
        return future.result()

    def controllers(self):
        response = self.call(self.list_client, ListControllers.Request())
        return {c.name: c for c in response.controller}

    def wait_for_states(self, expected, timeout=180.0):
        """Wait until every controller in expected ({name: state}) has that state."""
        last = {}

        def ready():
            nonlocal last
            try:
                last = {n: c.state for n, c in self.controllers().items()}
            except TimeoutError:
                return False
            return all(last.get(n) == s for n, s in expected.items())
        if not self.spin_until(ready, timeout, period=0.5):
            raise TimeoutError(f'controllers not ready: expected {expected}, have {last}')
        return last

    def switch(self, activate=(), deactivate=(), strict=True, timeout=10.0):
        request = SwitchController.Request()
        request.activate_controllers = list(activate)
        request.deactivate_controllers = list(deactivate)
        request.strictness = SwitchController.Request.STRICT if strict else \
            SwitchController.Request.BEST_EFFORT
        request.activate_asap = True
        request.timeout = Duration(sec=int(timeout), nanosec=0)
        return self.call(self.switch_client, request, timeout + 10.0).ok

    def destroy(self):
        self.node.destroy_node()


def spawn_controller(name, *arguments, timeout=120):
    """Load (and by default activate) a controller with the controller_manager spawner."""
    command = ['ros2', 'run', 'controller_manager', 'spawner', name,
               '--controller-manager', CM, '--controller-manager-timeout', '60', *arguments]
    return subprocess.run(command, capture_output=True, text=True, timeout=timeout)
