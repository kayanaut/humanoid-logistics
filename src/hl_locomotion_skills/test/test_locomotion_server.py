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
The locomotion server against a simulated base: late localisation, lost box, E-stop, busy server.

The base integrates each command over 20 ms and answers with the next /odom, so the test runs
without Gazebo and faster than real time.
"""

import importlib.util
import math
import pathlib
import threading
import time

from geometry_msgs.msg import TransformStamped, TwistStamped
from hl_msgs.action import ApproachObject, Retreat
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from tf2_ros import StaticTransformBroadcaster
from vision_msgs.msg import Detection3D, Detection3DArray

SCRIPT = pathlib.Path(__file__).resolve().parents[1] / 'scripts' / 'locomotion_server.py'
STEP = 0.02  # s of simulated time per odometry message


class Base(Node):
    """A base that follows every command at once, and the world around it."""

    def __init__(self):
        super().__init__('mock_base')
        self.pose, self.velocity, self.time = [0.0, 0.0, 0.0], (0.0, 0.0, 0.0), 1.0
        self.box = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.odometry_pub = self.create_publisher(Odometry, '/odom', 1)
        self.objects_pub = self.create_publisher(Detection3DArray, '/hl/objects', 10)
        self.estop_pub = self.create_publisher(Bool, '/hl/safety/estop', latched)
        self.transforms = StaticTransformBroadcaster(self)
        self.create_subscription(TwistStamped, '/hl/cmd_vel_skill', self._on_command, 1)
        self.create_timer(0.01, self._step)

    def localise(self):
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = 'map', 'odom'
        transform.transform.rotation.w = 1.0
        self.transforms.sendTransform(transform)

    def stamp(self, header):
        header.stamp.sec = int(self.time)
        header.stamp.nanosec = int(self.time % 1.0 * 1e9)

    def _on_command(self, msg):
        twist = msg.twist
        self.velocity = (twist.linear.x, twist.linear.y, twist.angular.z)

    def _step(self):
        self.time += STEP
        x, y, yaw = self.velocity
        cos, sin = math.cos(self.pose[2]), math.sin(self.pose[2])
        self.pose[0] += (cos * x - sin * y) * STEP
        self.pose[1] += (sin * x + cos * y) * STEP
        self.pose[2] += yaw * STEP
        odometry = Odometry()
        self.stamp(odometry.header)
        odometry.header.frame_id = 'odom'
        odometry.pose.pose.position.x, odometry.pose.pose.position.y = self.pose[:2]
        odometry.pose.pose.orientation.z = math.sin(self.pose[2] / 2.0)
        odometry.pose.pose.orientation.w = math.cos(self.pose[2] / 2.0)
        odometry.twist.twist.linear.x, odometry.twist.twist.linear.y = x, y
        odometry.twist.twist.angular.z = yaw
        self.odometry_pub.publish(odometry)
        if self.box is not None:
            detections, detection = Detection3DArray(), Detection3D(id='box')
            self.stamp(detections.header)
            detections.header.frame_id = 'map'
            detection.bbox.center.position.x, detection.bbox.center.position.y = self.box
            detections.detections.append(detection)
            self.objects_pub.publish(detections)


class Setup:
    """The real server, the mock base and one client per skill."""

    def __init__(self):
        spec = importlib.util.spec_from_file_location('locomotion_server', SCRIPT)
        self.module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.module)
        self.server, self.base = self.module.LocomotionServer(), Base()
        self.executor = MultiThreadedExecutor(num_threads=6)
        for node in (self.server, self.base):
            self.executor.add_node(node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        self.clients = {action: ActionClient(self.base, action, name) for action, name in (
            (ApproachObject, '/hl/approach_object'), (Retreat, '/hl/retreat'))}
        assert all(client.wait_for_server(timeout_sec=20.0) for client in self.clients.values())

    def send(self, action, goal):
        future = self.clients[action].send_goal_async(goal)
        assert wait(future.done)
        return future.result()

    @staticmethod
    def result(handle, timeout=30.0):
        future = handle.get_result_async()
        assert wait(future.done, timeout)
        return future.result().result

    def close(self):
        self.executor.shutdown()
        self.thread.join(timeout=10.0)
        self.server.destroy_node()
        self.base.destroy_node()


def wait(condition, timeout=10.0):
    end = time.monotonic() + timeout
    while not condition() and time.monotonic() < end:
        time.sleep(0.005)
    return condition()


@pytest.fixture
def setup():
    rclpy.init()
    running = Setup()
    yield running
    running.close()
    rclpy.shutdown()


def approach(object_id='box', x=1.0, standoff=0.3):
    goal = ApproachObject.Goal(object_id=object_id, heading=0.0, standoff=standoff)
    goal.target_pose.header.frame_id = 'map'
    goal.target_pose.pose.position.x = x
    return goal


def test_a_skill_waits_for_the_map(setup):
    """Seed 3 of the first campaign failed here: the mission was faster than the transform."""
    handle = setup.send(Retreat, Retreat.Goal(distance=0.4))
    assert handle.accepted
    time.sleep(0.5)
    assert setup.base.pose == [0.0, 0.0, 0.0]
    setup.base.localise()
    assert setup.result(handle).success
    assert setup.base.pose == pytest.approx([-0.4, 0.0, 0.0], abs=0.035)


def test_a_skill_without_a_map_fails(setup):
    setup.module.LOCALISATION_WAIT = 0.3
    result = setup.result(setup.send(Retreat, Retreat.Goal(distance=0.4)))
    assert not result.success and 'not localised' in result.failure_reason


def test_the_approach_follows_the_measured_box_and_steps_back(setup):
    setup.base.localise()
    setup.base.box = (1.06, 0.04)  # not where the goal says
    result = setup.result(setup.send(ApproachObject, approach()))
    assert result.success, result.failure_reason
    assert setup.base.pose == pytest.approx([0.76, 0.04, 0.0], abs=0.01)
    assert max(abs(result.distance_error), abs(result.lateral_error)) < 0.006

    result = setup.result(setup.send(Retreat, Retreat.Goal(distance=0.4)))
    assert result.success and result.distance == pytest.approx(0.4, abs=0.035)
    assert setup.base.pose[0] == pytest.approx(0.36, abs=0.04)


def test_a_lost_box_ends_the_approach(setup):
    setup.base.localise()
    result = setup.result(setup.send(ApproachObject, approach()))
    assert not result.success and 'out of sight' in result.failure_reason
    assert wait(lambda: setup.base.velocity == (0.0, 0.0, 0.0))


def test_estop_ends_the_motion_and_blocks_the_next_one(setup):
    setup.base.localise()
    handle = setup.send(Retreat, Retreat.Goal(distance=1.5))
    assert wait(lambda: setup.base.pose[0] < -0.2)
    assert not setup.send(Retreat, Retreat.Goal(distance=0.2)).accepted   # one skill at a time
    setup.base.estop_pub.publish(Bool(data=True))
    assert setup.result(handle).failure_reason == 'E-stop engaged'
    assert wait(lambda: setup.base.velocity == (0.0, 0.0, 0.0))
    assert not setup.send(Retreat, Retreat.Goal(distance=0.1)).accepted
    setup.base.estop_pub.publish(Bool(data=False))
    assert wait(lambda: not setup.server.estop)
    assert setup.send(Retreat, Retreat.Goal(distance=0.1)).accepted


def test_cancel_stops_the_robot(setup):
    setup.base.localise()
    handle = setup.send(Retreat, Retreat.Goal(distance=1.5))
    assert wait(lambda: setup.base.pose[0] < -0.2)
    assert wait(handle.cancel_goal_async().done)
    assert setup.result(handle).failure_reason == 'canceled'
    assert wait(lambda: setup.base.velocity == (0.0, 0.0, 0.0))
