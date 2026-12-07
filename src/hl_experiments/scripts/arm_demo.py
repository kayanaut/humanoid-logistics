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
Move the arms of the running simulation, so that there is something to watch.

    ros2 run hl_experiments arm_demo.py [--cycles 3]      (--cycles 0 repeats until Ctrl-C)

Start it before or after the simulation: it waits up to --wait seconds for the arm controllers,
and it ends when the simulation stops, for example when its Gazebo window closes.

The robot is pinned in P0 and its legs are held, so only the arms can move. The arms change
owner in one STRICT switch, from arms_freeze_controller to arms_trajectory_controller, which
plays the motion: both arms reach forward and spread to the sides, the right hand waves, and the
arms return to the stand posture. At the end, or on Ctrl-C, the freeze controller takes the arms
back. Forward kinematics of the URDF keeps the hands at least 0.3 m above the table and 0.15 m
away from the head in every pose.
"""

import argparse
import sys
import time

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, SwitchController
import rclpy
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from trajectory_msgs.msg import JointTrajectoryPoint
import yaml

FREEZE = 'arms_freeze_controller'
TRAJECTORY = 'arms_trajectory_controller'

# Arm poses [rad]. Arm joints that a pose does not name keep their 'stand' value.
REACH = {
    'left_shoulder_pitch_joint': -1.3, 'left_shoulder_roll_joint': 0.1,
    'left_elbow_joint': 1.3,
    'right_shoulder_pitch_joint': -1.3, 'right_shoulder_roll_joint': -0.1,
    'right_elbow_joint': 1.3,
}
SPREAD = {
    'left_shoulder_pitch_joint': 0.0, 'left_shoulder_roll_joint': 1.5,
    'left_elbow_joint': 1.4,
    'right_shoulder_pitch_joint': 0.0, 'right_shoulder_roll_joint': -1.5,
    'right_elbow_joint': 1.4,
}
# Right upper arm out to the side and forearm upright: the elbow then swings the hand sideways.
WAVE = {
    'right_shoulder_pitch_joint': 0.0, 'right_shoulder_roll_joint': -1.5,
    'right_shoulder_yaw_joint': -1.57, 'right_elbow_joint': 0.0,
}
WAVE_OUT = {**WAVE, 'right_elbow_joint': 0.5}
WAVE_IN = {**WAVE, 'right_elbow_joint': -0.5}
# (duration of the segment [s], pose at its end); the arms stop briefly at every pose.
MOTION = [
    (2.0, REACH), (2.0, SPREAD), (2.0, WAVE),
    (0.6, WAVE_OUT), (0.6, WAVE_IN), (0.6, WAVE_OUT), (0.6, WAVE_IN), (0.6, WAVE),
    (2.0, {}),
]


def load_yaml(package, relative_path):
    with open(f'{get_package_share_directory(package)}/{relative_path}') as f:
        return yaml.safe_load(f)


def duration(seconds):
    nanoseconds = int(round(seconds * 1e9))
    return Duration(sec=nanoseconds // 10**9, nanosec=nanoseconds % 10**9)


class SimulationStopped(Exception):
    """The simulation went away, for example because its Gazebo window was closed."""


class ArmDemo:

    def __init__(self, node):
        self.node = node
        self.list_client = node.create_client(
            ListControllers, '/controller_manager/list_controllers')
        self.switch_client = node.create_client(
            SwitchController, '/controller_manager/switch_controller')
        self.action = ActionClient(
            node, FollowJointTrajectory, f'/{TRAJECTORY}/follow_joint_trajectory')
        controllers = load_yaml('hl_control', 'config/controllers_pinned.yaml')
        self.joints = controllers[TRAJECTORY]['ros__parameters']['joints']
        stand = load_yaml('hl_description', 'config/postures.yaml')['postures']['stand']
        self.stand = {joint: stand.get(joint, 0.0) for joint in self.joints}
        self.handle = None

    def call(self, client, request, timeout=10.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'{client.srv_name} is not available; is the simulation running?')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(f'{client.srv_name} did not answer')
        return future.result()

    def states(self, timeout=10.0):
        response = self.call(self.list_client, ListControllers.Request(), timeout)
        return {controller.name: controller.state for controller in response.controller}

    def simulation_running(self):
        try:
            self.states(timeout=2.0)
        except RuntimeError:
            return False
        return True

    def wait_until_ready(self, timeout):
        """Wait until the simulation has loaded both arm controllers and activated one of them."""
        deadline = time.monotonic() + timeout
        waiting = False
        while True:
            try:
                states = self.states(timeout=2.0)
            except RuntimeError:
                states = {}
            if (FREEZE in states and TRAJECTORY in states and
                    'active' in (states[FREEZE], states[TRAJECTORY])):
                return states
            if time.monotonic() > deadline:
                raise RuntimeError(
                    f'no simulation with active arm controllers after {timeout:.0f} s;'
                    ' start it with: scripts/dev.sh sim headless:=false')
            if not waiting:
                print('waiting for the simulation and its arm controllers ...', flush=True)
                waiting = True
            time.sleep(1.0)

    def switch(self, activate, deactivate):
        request = SwitchController.Request()
        request.activate_controllers = [activate]
        request.deactivate_controllers = [deactivate]
        request.strictness = SwitchController.Request.STRICT
        request.timeout = duration(5.0)
        if not self.call(self.switch_client, request).ok:
            raise RuntimeError(f'controller_manager refused the switch {deactivate} -> {activate}')
        print(f'arms: {deactivate} -> {activate}', flush=True)

    def goal(self):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(self.joints)
        elapsed = 0.0
        for seconds, pose in MOTION:
            elapsed += seconds
            point = JointTrajectoryPoint()
            point.positions = [pose.get(joint, self.stand[joint]) for joint in self.joints]
            point.velocities = [0.0] * len(self.joints)
            point.time_from_start = duration(elapsed)
            goal.trajectory.points.append(point)
        return goal

    def play(self):
        if not self.action.wait_for_server(timeout_sec=10.0):
            if not self.simulation_running():
                raise SimulationStopped()
            raise RuntimeError(f'{TRAJECTORY} offers no trajectory action')
        sent = self.action.send_goal_async(self.goal())
        rclpy.spin_until_future_complete(self.node, sent, timeout_sec=10.0)
        if not sent.done() or not sent.result().accepted:
            raise RuntimeError(f'{TRAJECTORY} rejected the motion')
        self.handle = sent.result()
        result = self.handle.get_result_async()
        # The motion runs in simulation time, so a paused simulation only makes it wait. Once a
        # second, the controller_manager must answer; if it does not, the simulation has gone.
        while not result.done():
            rclpy.spin_until_future_complete(self.node, result, timeout_sec=1.0)
            if not result.done() and not self.simulation_running():
                self.handle = None
                raise SimulationStopped()
        self.handle = None
        outcome = result.result().result
        if outcome.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise RuntimeError(f'the motion failed: {outcome.error_string} ({outcome.error_code})')

    def cancel(self):
        if self.handle is not None:
            future = self.handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
            self.handle = None


def main():
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('--cycles', type=int, default=1,
                        help='how often to play the motion; 0 repeats it until Ctrl-C')
    parser.add_argument('--wait', type=float, default=180.0,
                        help='how long to wait for the simulation to start [s]')
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])

    # Ctrl-C raises KeyboardInterrupt instead of shutting rclpy down, so that the arms can still
    # be handed back to the freeze controller.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('hl_arm_demo')
    demo = ArmDemo(node)
    switched = False
    code = 0
    try:
        states = demo.wait_until_ready(args.wait)
        if states[TRAJECTORY] != 'active':
            demo.switch(activate=TRAJECTORY, deactivate=FREEZE)
            switched = True
        cycle = 0
        while args.cycles <= 0 or cycle < args.cycles:
            cycle += 1
            total = f'/{args.cycles}' if args.cycles > 0 else ''
            print(f'motion {cycle}{total}: reach, spread, wave, stand', flush=True)
            demo.play()
    except KeyboardInterrupt:
        print('interrupted', flush=True)
        demo.cancel()
    except SimulationStopped:
        print('the simulation stopped, so the arm demo ends', flush=True)
        switched = False  # its controllers are gone; there is nothing to hand back
    except RuntimeError as error:
        print(f'arm_demo: {error}', file=sys.stderr, flush=True)
        code = 1
    finally:
        if switched:
            try:
                demo.switch(activate=FREEZE, deactivate=TRAJECTORY)
            except (RuntimeError, KeyboardInterrupt) as error:
                print(f'arm_demo: the arms stay with {TRAJECTORY}: {error}', file=sys.stderr)
                code = 1
        node.destroy_node()
        rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
