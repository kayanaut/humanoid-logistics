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
Locomotion skills next to the furniture: step up to a box or a slot, and step back.

    /hl/approach_object   hl_msgs/ApproachObject     closed loop on the measured box
    /hl/retreat           hl_msgs/Retreat            straight back from the furniture

The skills publish /hl/cmd_vel_skill and read /odom, so they do not know whether virtual joints
or legs carry the robot. Nav2 walks the long ways (hl_navigation). It keeps its distance from
everything, while these skills have to come close; they are slow and bounded instead.

They also watch the LiDAR cloud without the robot (/hl/navigation/points). Points on the furniture
of /map are no obstacle. Any other point in the zone of hl_locomotion_skills.clearance stops the
robot. It goes on when the zone clears within BLOCKED_WAIT seconds; otherwise the skill fails. A
cloud that is older than CLOUD_TIMEOUT, or a missing map, counts as an obstacle, because the robot
would walk blind.

Every odometry message triggers one control step, and all limits count in its time stamps, so
the skills behave the same at any simulation speed.
"""

from functools import partial
import math
import threading
import time

from geometry_msgs.msg import TwistStamped
from hl_common.node_main import run
from hl_locomotion_skills.clearance import nearest_obstacle, StaticMap, to_survey
from hl_locomotion_skills.motion_laws import (
    AIM_AT_SLOT, Approach, in_frame, Retreat as RetreatLaw, Stall, STOPPED, WalkBack, WalkIn)
from hl_msgs.action import ApproachObject, Retreat
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3DArray

STANDING = (0.005, 0.01)     # m/s, rad/s: slower than this counts as standing
STANDING_STEPS = 5           # consecutive odometry messages
ODOMETRY_WAIT = 5.0          # s of wall time without /odom before a skill gives up
LOCALISATION_WAIT = 10.0     # s of wall time for the map transform, which may follow the start-up
BLOCKED_WAIT = 3.0           # s of simulated time that an obstacle may stand in the zone
MEASURED_AGE = 10.0          # s, that a measured mark still says where its furniture stands
CLOUD_TIMEOUT = 1.0          # s of simulated time after which the LiDAR cloud counts as lost
BASE_FRAME = 'base_footprint'
MOVING = 1e-3                # m/s or rad/s: a command above this moves the robot


class SkillError(RuntimeError):
    """The skill ended without reaching its goal."""


class Canceled(SkillError):
    """The client canceled the goal."""


def yaw_of(orientation):
    return math.atan2(2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
                      1.0 - 2.0 * (orientation.y ** 2 + orientation.z ** 2))


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def rotation_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class LocomotionServer(Node):

    def __init__(self):
        super().__init__('hl_locomotion_skills')
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.approach_timeout = self.declare_parameter('approach_timeout', 30.0).value
        self.object_timeout = self.declare_parameter('object_timeout', 2.0).value
        self.clearance_check = self.declare_parameter('clearance_check', True).value
        # A walking robot ignores small commands, so its skills stop early instead of creeping.
        self.walking = self.declare_parameter('walking', False).value
        self.callbacks = ReentrantCallbackGroup()
        self.odometry = None
        self.odometry_arrived = threading.Condition()
        self.objects = {}
        self.surveyed = {}      # where the map has a mark that /hl/stations measures
        self.surface = None     # m, the height under the box that the robot walked up to
        self.estop = False
        self.cloud = None   # (stamp [s], points in base_footprint [m]) of the latest LiDAR cloud
        self.static_map = None
        self._busy = threading.Lock()

        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.command_pub = self.create_publisher(TwistStamped, '/hl/cmd_vel_skill', 1)
        self.create_subscription(Odometry, '/odom', self._on_odometry, 1,
                                 callback_group=self.callbacks)
        # Boxes, and truck slots that hl_navigation/station_fit.py measured.
        for topic, measured_slot in (('/hl/objects', False), ('/hl/stations', True)):
            self.create_subscription(
                Detection3DArray, topic, partial(self._on_objects, measured_slot=measured_slot),
                10, callback_group=self.callbacks)
        self.create_subscription(
            OccupancyGrid, '/map', self._on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE), callback_group=self.callbacks)
        self.create_subscription(PointCloud2, '/hl/navigation/points', self._on_cloud,
                                 qos_profile_sensor_data, callback_group=self.callbacks)
        self.create_subscription(
            Bool, '/hl/safety/estop', self._on_estop,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE), callback_group=self.callbacks)
        self._servers = [
            ActionServer(self, action, name, execute, goal_callback=self._on_goal,
                         cancel_callback=lambda _: CancelResponse.ACCEPT,
                         callback_group=self.callbacks)
            for action, name, execute in (
                (ApproachObject, '/hl/approach_object', self._approach),
                (Retreat, '/hl/retreat', self._retreat))]
        self.get_logger().info('Locomotion skills ready')

    # -- measured state ----------------------------------------------------------------------
    def _on_odometry(self, msg):
        with self.odometry_arrived:
            self.odometry = msg
            self.odometry_arrived.notify_all()

    def _on_objects(self, msg, measured_slot):
        if msg.header.frame_id != self.map_frame:
            return
        for detection in msg.detections:
            center = detection.bbox.center
            # A box may stand at any angle, but the robot faces a slot as the slot does.
            self.objects[detection.id] = (
                seconds(msg.header.stamp), (center.position.x, center.position.y),
                yaw_of(center.orientation) if measured_slot else None,
                None if measured_slot else center.position.z - detection.bbox.size.z / 2.0)

    def _on_estop(self, msg):
        self.estop = bool(msg.data)

    def _on_map(self, msg):
        grid = np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        origin = msg.info.origin.position
        # Unknown cells lie only inside furniture (hl_navigation floor_map.py).
        self.static_map = StaticMap(
            (grid >= 65) | (grid < 0), msg.info.resolution, (origin.x, origin.y))

    def _on_cloud(self, cloud):
        """Keep the latest cloud in the base frame, without the points on the map's furniture."""
        if self.static_map is None:
            return
        stamp = Time.from_msg(cloud.header.stamp)
        try:
            # The transforms at acquisition time, because the base moves between two clouds.
            to_base = self.tf_buffer.lookup_transform(
                BASE_FRAME, cloud.header.frame_id, stamp).transform
            base_in_map = self.tf_buffer.lookup_transform(
                self.map_frame, BASE_FRAME, stamp).transform
        except TransformException:
            return
        points = point_cloud2.read_points_numpy(cloud, ['x', 'y', 'z'])
        points = points[np.isfinite(points).all(axis=1)]
        offset = to_base.translation
        points = points @ rotation_matrix(to_base.rotation).T + (offset.x, offset.y, offset.z)
        offset = base_in_map.translation
        in_map = points @ rotation_matrix(base_in_map.rotation).T + (offset.x, offset.y, offset.z)
        now = seconds(cloud.header.stamp)
        explained = self.static_map.explains(in_map[:, :2])
        for object_id, surveyed in list(self.surveyed.items()):
            seen, place, yaw, _ = self.objects[object_id]
            # The furniture stands where the LiDAR measured it, not where the estimate puts it.
            if yaw is not None and now - seen <= MEASURED_AGE:
                explained |= self.static_map.explains(
                    to_survey(in_map[:, :2], surveyed, (*place, yaw)))
        if self.surface is not None:    # the table, wherever the estimate puts it
            explained |= self.static_map.carries(in_map, self.surface)
        self.cloud = (now, points[~explained])

    def _obstacle(self, now, remaining):
        """Return a text that names the obstacle in the zone, or None when the zone is free."""
        if not self.clearance_check:
            return None
        cloud = self.cloud
        if self.static_map is None:
            return 'no map'
        if cloud is None or now - cloud[0] > CLOUD_TIMEOUT:
            return f'no LiDAR cloud for {CLOUD_TIMEOUT:.0f} s'
        nearest = nearest_obstacle(cloud[1], remaining)
        if nearest is None:
            return None
        return (f'an obstacle {math.hypot(*nearest):.2f} m from the robot '
                f'(x {nearest[0]:.2f} m, y {nearest[1]:.2f} m)')

    def _next_odometry(self):
        with self.odometry_arrived:
            if not self.odometry_arrived.wait(timeout=ODOMETRY_WAIT):
                raise SkillError(f'no /odom for {ODOMETRY_WAIT:.0f} s')
            return self.odometry

    def _wait_until_localised(self):
        """Wait for the first map transform: a mission may start while TF is still connecting."""
        frame = self._next_odometry().header.frame_id
        deadline = time.monotonic() + LOCALISATION_WAIT
        while not self.tf_buffer.can_transform(self.map_frame, frame, Time()):
            if time.monotonic() > deadline:
                raise SkillError(f'the robot is not localised: no transform from {frame} to '
                                 f'{self.map_frame} within {LOCALISATION_WAIT:.0f} s')
            time.sleep(0.05)

    def _pose(self, odometry):
        """Return (x, y, yaw) of the robot in the map frame."""
        try:
            offset = self.tf_buffer.lookup_transform(
                self.map_frame, odometry.header.frame_id, Time()).transform
        except TransformException as error:
            raise SkillError(f'the robot is not localised: {error}') from error
        point, turn = odometry.pose.pose.position, yaw_of(offset.rotation)
        return (offset.translation.x + math.cos(turn) * point.x - math.sin(turn) * point.y,
                offset.translation.y + math.sin(turn) * point.x + math.cos(turn) * point.y,
                turn + yaw_of(odometry.pose.pose.orientation))

    # -- motion ------------------------------------------------------------------------------
    def _command(self, stamp, velocity):
        command = TwistStamped()
        command.header.stamp = stamp
        command.header.frame_id = 'base_footprint'
        command.twist.linear.x, command.twist.linear.y, command.twist.angular.z = map(
            float, velocity)
        self.command_pub.publish(command)

    def _walk(self, handle, step, remaining, timeout, report):
        """
        Command the velocity of `step(pose, now)` until it is done and the robot stands still.

        `remaining(pose)` gives what is left to walk, (ahead, left), for the zone that must stay
        free. Return the last pose. The robot also stops when the skill fails or is canceled.
        """
        odometry = self._next_odometry()
        started, standing, blocked_since = seconds(odometry.header.stamp), 0, None
        stall = Stall() if self.walking else None    # a planar base is moved, so it cannot stall
        try:
            while True:
                now = seconds(odometry.header.stamp)
                if self.estop:
                    raise SkillError('E-stop engaged')
                if handle.is_cancel_requested:
                    raise Canceled('canceled')
                if now - started > timeout:
                    raise SkillError(f'goal not reached within {timeout:.0f} s')
                pose = self._pose(odometry)
                velocity, done = step(pose, now)
                obstacle = (self._obstacle(now, remaining(pose))
                            if max(map(abs, velocity)) > MOVING else None)
                if obstacle:
                    blocked_since = now if blocked_since is None else blocked_since
                    if now - blocked_since > BLOCKED_WAIT:
                        raise SkillError(f'blocked for {BLOCKED_WAIT:.0f} s by {obstacle}')
                    velocity, done = STOPPED, False
                else:
                    blocked_since = None
                # A walking robot that presses against furniture steps on the spot.
                if stall and stall.update(pose, velocity, now):
                    raise SkillError(f'stalled: walked on the spot for {stall.time:.0f} s')
                self._command(odometry.header.stamp, velocity)
                twist = odometry.twist.twist
                slow = (math.hypot(twist.linear.x, twist.linear.y) < STANDING[0] and
                        abs(twist.angular.z) < STANDING[1])
                standing = standing + 1 if done and slow else 0
                if standing >= STANDING_STEPS:
                    return pose
                report(pose)
                odometry = self._next_odometry()
        finally:
            self._command(odometry.header.stamp, STOPPED)

    def _on_goal(self, _request):
        if self.estop or not self._busy.acquire(blocking=False):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _run(self, handle, result, skill):
        """Run a skill and end its goal in a defined state; return the failure, or None."""
        failure = None
        try:
            self._wait_until_localised()
            skill()
            handle.succeed()
        except Canceled as error:
            failure = str(error)
            handle.canceled()
        except Exception as error:  # noqa: BLE001
            failure = str(error)
            self.get_logger().error(f'{type(handle.request).__name__}: {failure}')
            handle.abort()
        finally:
            self._busy.release()
        return failure

    def _check_frame(self, pose_stamped):
        if pose_stamped.header.frame_id != self.map_frame:
            raise SkillError(f'expected a pose in {self.map_frame}, got '
                             f"'{pose_stamped.header.frame_id}'")

    # -- skills ------------------------------------------------------------------------------
    def _approach(self, handle):
        request, result = handle.request, ApproachObject.Result()

        def skill():
            self._check_frame(request.target_pose)
            if not 0.2 <= request.standoff <= 1.5:
                raise SkillError('standoff must be between 0.2 and 1.5 m')
            law = (WalkIn if self.walking else Approach)(request.heading, request.standoff)
            point = request.target_pose.pose.position
            state = {'target': (point.x, point.y), 'started': None}
            # How the robot stands to the target pose of the goal, which may be a slot.
            facing = yaw_of(request.target_pose.pose.orientation) - request.heading
            self.surface = None

            def step(pose, now):
                state['started'] = state['started'] or now
                if request.object_id:
                    seen, target, slot_yaw, underside = self.objects.get(
                        request.object_id, (None,) * 4)
                    if seen is not None and now - seen <= self.object_timeout:
                        state['target'] = target
                        if slot_yaw is None:
                            self.surface = underside
                        else:    # the heading as the slot was measured
                            law.heading = slot_yaw - facing
                            law.aim = AIM_AT_SLOT    # the planar law ignores it
                            self.surveyed[request.object_id] = (
                                point.x, point.y, facing + request.heading)
                    elif now - max(seen or 0.0, state['started']) > self.object_timeout:
                        raise SkillError(f'{request.object_id} is out of sight')
                if self.walking:
                    return law.step(pose, state['target'], now)
                return law.step(pose, state['target'])

            def report(pose):
                error = law.parking_error(pose, state['target'])
                handle.publish_feedback(ApproachObject.Feedback(
                    stage='approach', distance=math.hypot(error[0], error[1])))

            def remaining(pose):
                if self.walking:
                    return law.remaining(pose, state['target'])
                return law.parking_error(pose, state['target'])[:2]
            pose = self._walk(handle, step, remaining, self.approach_timeout, every(10, report))
            error = law.parking_error(pose, state['target'])
            # The result tells where the robot stands, not what is left to walk.
            result.distance_error, result.lateral_error, result.heading_error = (
                error[0], -error[1], -error[2])
            self.get_logger().info(
                f'HL_PARKED distance_m={result.distance_error:.4f} '
                f'side_m={result.lateral_error:.4f} '
                f'heading_deg={math.degrees(result.heading_error):.2f}')

        result.failure_reason = self._run(handle, result, skill) or ''
        result.success = not result.failure_reason
        return result

    def _retreat(self, handle):
        result = Retreat.Result()

        def skill():
            distance = handle.request.distance
            if not 0.0 < distance <= 1.5:
                raise SkillError('the retreat distance must be between 0 and 1.5 m')
            law = (WalkBack if self.walking else RetreatLaw)(
                self._pose(self._next_odometry()), distance)

            def report(pose):
                handle.publish_feedback(Retreat.Feedback(distance=distance - law.walked(pose)))
            pose = self._walk(handle, lambda pose, _now: law.step(pose),
                              lambda pose: in_frame(pose, law.goal)[:2], self.approach_timeout,
                              every(10, report))
            result.distance = law.walked(pose)

        result.failure_reason = self._run(handle, result, skill) or ''
        result.success = not result.failure_reason
        return result


def every(count, function):
    """Return a function that passes only every `count`-th call on."""
    calls = [0]

    def call(*arguments):
        if calls[0] % count == 0:
            function(*arguments)
        calls[0] += 1
    return call


if __name__ == '__main__':
    run(LocomotionServer, threads=4)
