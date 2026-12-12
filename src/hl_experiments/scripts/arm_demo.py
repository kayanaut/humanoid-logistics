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

The robot is pinned and its legs are held, so only the arms move. The upper body changes owner
in one STRICT switch, from arms_freeze_controller and waist_yaw_freeze_controller to
upper_body_trajectory_controller, which plays the motion as a goal for the arm joints only:
both arms spread to the sides with the forearms upright, the right hand waves, and the arms
return to the pose they started from. At the end, or on Ctrl-C, the freeze controllers take the
upper body back. In the P1 cell (spawn posture 'home'), every pose and the straight joint paths
between them keep the arms 4 cm or more from table, shelf, box and body (test/test_arm_demo.py).
A forward reach would sweep the arms through the box, so the motion has none.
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
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
import yaml

FREEZE = ['arms_freeze_controller', 'waist_yaw_freeze_controller']
TRAJECTORY = 'upper_body_trajectory_controller'

# Arm poses [rad]. Arm joints that a pose does not name keep their start value.
# Upper arms out to the sides, forearms upright: clear of the shelf's back wall.
SPREAD = {
    'left_shoulder_pitch_joint': 0.0, 'left_shoulder_roll_joint': 1.3,
    'left_shoulder_yaw_joint': 1.5, 'left_elbow_joint': 0.0,
    'right_shoulder_pitch_joint': 0.0, 'right_shoulder_roll_joint': -1.3,
    'right_shoulder_yaw_joint': -1.5, 'right_elbow_joint': 0.0,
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
    (2.5, SPREAD), (2.0, WAVE),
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
        self.joints = [j for j in controllers[TRAJECTORY]['ros__parameters']['joints']
                       if j != 'waist_yaw_joint']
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
            if (FREEZE[0] in states and TRAJECTORY in states and
                    'active' in (states[FREEZE[0]], states[TRAJECTORY])):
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
        request.activate_controllers = list(activate)
        request.deactivate_controllers = list(deactivate)
        request.strictness = SwitchController.Request.STRICT
        request.timeout = duration(5.0)
        if not self.call(self.switch_client, request).ok:
            raise RuntimeError(f'controller_manager refused the switch {deactivate} -> {activate}')
        print(f"upper body: {', '.join(deactivate)} -> {', '.join(activate)}", flush=True)

    def start_pose(self, timeout=10.0):
        """Return the current arm joint positions, from one /joint_states message."""
        received = []
        subscription = self.node.create_subscription(
            JointState, '/joint_states', received.append, 10)
        deadline = time.monotonic() + timeout
        while not received and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.5)
        self.node.destroy_subscription(subscription)
        if not received:
            raise RuntimeError('no /joint_states message; is the simulation running?')
        positions = dict(zip(received[-1].name, received[-1].position))
        return {joint: positions[joint] for joint in self.joints}

    def goal(self, start):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(self.joints)
        elapsed = 0.0
        for seconds, pose in MOTION:
            elapsed += seconds
            point = JointTrajectoryPoint()
            point.positions = [pose.get(joint, start[joint]) for joint in self.joints]
            point.velocities = [0.0] * len(self.joints)
            point.time_from_start = duration(elapsed)
            goal.trajectory.points.append(point)
        return goal

    def play(self, start):
        if not self.action.wait_for_server(timeout_sec=10.0):
            if not self.simulation_running():
                raise SimulationStopped()
            raise RuntimeError(f'{TRAJECTORY} offers no trajectory action')
        sent = self.action.send_goal_async(self.goal(start))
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
        start = demo.start_pose()
        if states[TRAJECTORY] != 'active':
            demo.switch(activate=[TRAJECTORY], deactivate=FREEZE)
            switched = True
        cycle = 0
        while args.cycles <= 0 or cycle < args.cycles:
            cycle += 1
            total = f'/{args.cycles}' if args.cycles > 0 else ''
            print(f'motion {cycle}{total}: spread, wave, back', flush=True)
            demo.play(start)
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
                demo.switch(activate=FREEZE, deactivate=[TRAJECTORY])
            except (RuntimeError, KeyboardInterrupt) as error:
                print(f'arm_demo: the arms stay with {TRAJECTORY}: {error}', file=sys.stderr)
                code = 1
        node.destroy_node()
        rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
