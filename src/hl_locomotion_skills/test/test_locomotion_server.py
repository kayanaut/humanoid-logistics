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

The base integrates each command over 20 ms and answers with the next /odom and a LiDAR cloud, so
the test runs without Gazebo and faster than real time.
"""

import importlib.util
import math
import pathlib
import threading
import time

from geometry_msgs.msg import TransformStamped, TwistStamped
from hl_locomotion_skills.motion_laws import AIM, AIM_AT_SLOT
from hl_msgs.action import ApproachObject, Retreat
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from vision_msgs.msg import Detection3D, Detection3DArray

SCRIPT = pathlib.Path(__file__).resolve().parents[1] / 'scripts' / 'locomotion_server.py'
STEP = 0.02  # s of simulated time per odometry message


class Base(Node):
    """A base that follows every command at once, and the world around it."""

    def __init__(self):
        super().__init__('mock_base')
        self.pose, self.velocity, self.time = [0.0, 0.0, 0.0], (0.0, 0.0, 0.0), 1.0
        self.box = None
        self.obstacle = None     # (x, y) in the map; the LiDAR shows it as a small cluster
        self.cloud_on = True
        self.table_edge = True   # the LiDAR sees a table 0.14 m beyond the parked robot
        self.table_x = 0.9       # where the estimated pose puts that edge
        self.table_top = None    # m, the height under the box, if the detection tells it
        self.station = None      # (x, y) of a measured slot
        self.stuck = False       # the robot steps on the spot, as against furniture
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.odometry_pub = self.create_publisher(Odometry, '/odom', 1)
        self.objects_pub = self.create_publisher(Detection3DArray, '/hl/objects', 10)
        self.stations_pub = self.create_publisher(Detection3DArray, '/hl/stations', 10)
        self.estop_pub = self.create_publisher(Bool, '/hl/safety/estop', latched)
        self.cloud_pub = self.create_publisher(
            PointCloud2, '/hl/navigation/points', qos_profile_sensor_data)
        self.transforms = StaticTransformBroadcaster(self)
        self.base_transform = TransformBroadcaster(self)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', latched)
        self.create_subscription(TwistStamped, '/hl/cmd_vel_skill', self._on_command, 1)
        self.create_timer(0.01, self._step)

    def localise(self, mapped=True):
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = 'map', 'odom'
        transform.transform.rotation.w = 1.0
        self.transforms.sendTransform(transform)
        self.publish_map(mapped)

    def base_localisation_only(self):
        """Return the map transform without the map, for a test of the missing map."""
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = 'map', 'odom'
        transform.transform.rotation.w = 1.0
        return transform

    def publish_map(self, table):
        """Publish a hall of 4 m by 2 m with the table at x 0.9 to 1.4 m, if `table` is set."""
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.resolution, grid.info.width, grid.info.height = 0.05, 80, 40
        grid.info.origin.position.x, grid.info.origin.position.y = -1.0, -1.0
        cells = np.zeros((40, 80), dtype=np.int8)
        if table:
            cells[:, 38:68] = 100
        grid.data = cells.flatten().tolist()
        self.map_pub.publish(grid)

    def stamp(self, header):
        header.stamp.sec = int(self.time)
        header.stamp.nanosec = int(self.time % 1.0 * 1e9)

    def _on_command(self, msg):
        twist = msg.twist
        self.velocity = (twist.linear.x, twist.linear.y, twist.angular.z)

    def _step(self):
        self.time += STEP
        x, y, yaw = (0.0, 0.0, 0.0) if self.stuck else self.velocity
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
        base = TransformStamped()
        base.header.stamp, base.header.frame_id = odometry.header.stamp, 'odom'
        base.child_frame_id = 'base_footprint'
        base.transform.translation.x, base.transform.translation.y = self.pose[:2]
        base.transform.rotation.z = math.sin(self.pose[2] / 2.0)
        base.transform.rotation.w = math.cos(self.pose[2] / 2.0)
        self.base_transform.sendTransform(base)
        if self.cloud_on:
            self._publish_cloud(odometry.header)
        for publisher, name, place in ((self.objects_pub, 'box', self.box),
                                       (self.stations_pub, 'truck_slot', self.station)):
            if place is None:
                continue
            detections, detection = Detection3DArray(), Detection3D(id=name)
            self.stamp(detections.header)
            detections.header.frame_id = 'map'
            detection.bbox.center.position.x, detection.bbox.center.position.y = place
            if name == 'box' and self.table_top is not None:
                detection.bbox.center.position.z = self.table_top + 0.1
                detection.bbox.size.z = 0.2
            detections.detections.append(detection)
            publisher.publish(detections)

    def _publish_cloud(self, header):
        """Publish a far wall, and the obstacle as six points in the frame of the robot."""
        points = [(8.0, y / 10.0, 0.5) for y in range(-5, 6)]
        if self.obstacle is not None:
            points += [self._in_base(self.obstacle[0] + 0.01 * i, self.obstacle[1], 0.5)
                       for i in range(6)]
        if self.table_edge:
            points += [self._in_base(self.table_x, y / 10.0, 0.78) for y in range(-4, 5)]
        header = Header(stamp=header.stamp, frame_id='base_footprint')
        self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, points))

    def _in_base(self, x, y, z):
        """Return the world point as the robot sees it."""
        dx, dy = x - self.pose[0], y - self.pose[1]
        cos, sin = math.cos(self.pose[2]), math.sin(self.pose[2])
        return cos * dx + sin * dy, -sin * dx + cos * dy, z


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


def test_a_measured_slot_tells_where_the_furniture_stands(setup):
    setup.base.localise()
    setup.base.table_x = 0.75        # the estimated pose shows the furniture 0.15 m nearer
    result = setup.result(setup.send(ApproachObject, approach(object_id='', x=0.85)))
    assert not result.success and 'obstacle' in result.failure_reason

    setup.base.station = (0.85, 0.0)    # the slot, measured 0.15 m nearer than the map has it
    result = setup.result(setup.send(ApproachObject, approach(object_id='truck_slot')))
    assert result.success, result.failure_reason
    assert setup.base.pose[0] == pytest.approx(0.55, abs=0.01)
    result = setup.result(setup.send(Retreat, Retreat.Goal(distance=0.3)))
    assert result.success, result.failure_reason


def test_a_walking_robot_aims_shorter_only_at_a_measured_slot(setup):
    laws = []

    class Recorded(setup.module.WalkIn):
        def __init__(self, *args):
            super().__init__(*args)
            laws.append(self)

    setup.module.WalkIn = Recorded
    setup.server.walking = True
    setup.base.localise()
    for object_id, aim in (('', AIM), ('truck_slot', AIM_AT_SLOT)):
        setup.base.station = (0.85, 0.0) if object_id else None
        handle = setup.send(ApproachObject, approach(object_id=object_id, x=0.85))
        assert wait(lambda: laws and laws[-1].aim == aim), object_id
        handle.cancel_goal_async()
        assert not setup.result(handle).success
        laws.clear()


def test_the_box_tells_how_high_its_table_is(setup):
    setup.base.localise()
    setup.base.table_x = 0.77        # the estimated pose shows the table 0.13 m nearer
    setup.base.box = (0.95, 0.0)
    result = setup.result(setup.send(ApproachObject, approach(x=0.95)))
    assert not result.success and 'obstacle' in result.failure_reason

    setup.base.table_top = 0.78      # the edge of the mock table is at this height
    result = setup.result(setup.send(ApproachObject, approach(x=0.95)))
    assert result.success, result.failure_reason
    assert setup.base.pose[0] == pytest.approx(0.65, abs=0.01)
    result = setup.result(setup.send(Retreat, Retreat.Goal(distance=0.3)))
    assert result.success, result.failure_reason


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


def test_an_obstacle_behind_the_robot_stops_the_retreat_and_it_goes_on_when_it_leaves(setup):
    setup.base.localise()
    handle = setup.send(Retreat, Retreat.Goal(distance=1.0))
    assert wait(lambda: setup.base.pose[0] < -0.2)
    setup.base.obstacle = (-0.95, 0.0)
    assert wait(lambda: setup.base.velocity == (0.0, 0.0, 0.0))
    stopped_at = setup.base.pose[0]
    assert -0.45 < stopped_at < -0.2
    time.sleep(0.3)
    assert setup.base.pose[0] == pytest.approx(stopped_at, abs=0.005)
    setup.base.obstacle = None
    result = setup.result(handle)
    assert result.success, result.failure_reason
    assert result.distance == pytest.approx(1.0, abs=0.035)


def test_an_obstacle_that_stays_ends_the_retreat(setup):
    setup.base.localise()
    setup.base.obstacle = (-0.7, 0.0)
    result = setup.result(setup.send(Retreat, Retreat.Goal(distance=1.0)))
    assert not result.success
    assert 'blocked' in result.failure_reason and 'obstacle' in result.failure_reason
    assert setup.base.velocity == (0.0, 0.0, 0.0)


def test_an_obstacle_beside_the_robot_stops_the_approach(setup):
    setup.base.localise()
    setup.base.box = (1.06, 0.04)
    setup.base.obstacle = (0.2, 0.5)
    result = setup.result(setup.send(ApproachObject, approach()))
    assert not result.success and 'obstacle' in result.failure_reason
    assert setup.base.pose[0] < 0.5


def test_a_lost_lidar_ends_the_motion(setup):
    setup.base.cloud_on = False     # first: one cloud from before would still count for 1 s
    setup.base.localise()
    result = setup.result(setup.send(Retreat, Retreat.Goal(distance=0.4)))
    assert not result.success and 'no LiDAR cloud' in result.failure_reason
    assert setup.base.pose[0] > -0.05


def test_furniture_that_the_map_does_not_know_is_an_obstacle(setup):
    setup.base.localise(mapped=False)
    setup.base.box = (1.06, 0.04)
    result = setup.result(setup.send(ApproachObject, approach()))
    assert not result.success and 'obstacle' in result.failure_reason
    assert setup.base.pose[0] < 0.76


def test_a_missing_map_ends_the_motion(setup):
    setup.base.transforms.sendTransform(setup.base.base_localisation_only())
    result = setup.result(setup.send(Retreat, Retreat.Goal(distance=0.4)))
    assert not result.success and 'no map' in result.failure_reason


def test_a_walking_robot_that_does_not_move_ends_the_skill(setup):
    setup.base.localise()
    setup.server.walking = True
    setup.base.stuck = True
    result = setup.result(setup.send(Retreat, Retreat.Goal(distance=0.4)))
    assert not result.success and 'stalled' in result.failure_reason
    assert wait(lambda: setup.base.velocity == (0.0, 0.0, 0.0))
