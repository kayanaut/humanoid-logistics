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
"""Mocks and the base test case of the mission_manager tests, without Gazebo."""

import threading
import time
import unittest

from geometry_msgs.msg import Vector3
from hl_msgs.action import ExecuteMission, Pick, Place
from hl_msgs.msg import MissionEvent, MissionStatus
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from vision_msgs.msg import Detection3D, Detection3DArray

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
SCENARIO = 'seed: 0\nslot_pose: [-0.1, -0.29, 0.7, -1.57]\nbox:\n  size: [0.3, 0.2, 0.2]\n'


class Mocks(Node):
    """Scripted skill servers, detections, scenario record and E-stop lock."""

    scenario = SCENARIO

    def __init__(self):
        super().__init__('mission_mocks')
        self.group = group = ReentrantCallbackGroup()
        self.pick_plan, self.place_plan = [], []
        self.pick_calls = self.place_calls = self.cancels = 0
        self.pick_started = threading.Event()
        self.detect = True
        self.box = (0.28, 0.0, 0.88)
        self.scenario_pub = self.create_publisher(String, '/hl/sim/scenario', LATCHED)
        self.scenario_pub.publish(String(data=self.scenario))
        self.estop_pub = self.create_publisher(Bool, '/hl/safety/estop', LATCHED)
        self.estop_pub.publish(Bool(data=False))
        self.arms_pub = self.create_publisher(String, '/hl/manipulation/arms', LATCHED)
        self.objects_pub = self.create_publisher(Detection3DArray, '/hl/objects', 10)
        self.create_timer(0.1, self._publish_objects, callback_group=group)
        ActionServer(self, Pick, '/hl/manipulation/pick', self._pick,
                     cancel_callback=self._cancel, callback_group=group)
        ActionServer(self, Place, '/hl/manipulation/place', self._place,
                     cancel_callback=self._cancel, callback_group=group)

    def script(self, pick=(), place=(), detect=True):
        self.pick_plan, self.place_plan = list(pick), list(place)
        self.pick_calls = self.place_calls = self.cancels = 0
        self.pick_started.clear()
        self.detect = detect
        self.show_arms('home')

    def show_arms(self, state):
        self.arms_pub.publish(String(data=state))

    def _publish_objects(self):
        array = Detection3DArray()
        array.header.frame_id = 'map'
        array.header.stamp = self.get_clock().now().to_msg()
        if self.detect:
            detection = Detection3D()
            center = detection.bbox.center.position
            center.x, center.y, center.z = self.box
            detection.bbox.center.orientation.w = 1.0
            detection.bbox.size = Vector3(x=0.3, y=0.2, z=0.2)
            array.detections.append(detection)
        self.objects_pub.publish(array)

    def _cancel(self, _handle):
        self.cancels += 1
        return CancelResponse.ACCEPT

    def _run(self, handle, outcome, result, flag):
        if outcome == 'hang':
            while not handle.is_cancel_requested:
                time.sleep(0.02)
            handle.canceled()
            return result
        time.sleep(0.2)
        if outcome == 'ok':
            result.success = True
            setattr(result, flag, True)
            self.show_arms('holding' if flag == 'is_holding' else 'reaching')
            handle.succeed()
        elif outcome == 'unverified':
            result.success = True
            handle.succeed()
        elif outcome == 'grasped':      # fails after the grasp: the box stays in the hands
            self.show_arms('holding')
            time.sleep(0.2)
            result.failure_reason = 'mock grasped'
            handle.abort()
        elif outcome == 'abort':
            handle.abort()
        else:
            result.failure_code = outcome if outcome.isupper() else ''
            result.failure_reason = f'mock {outcome}'
            handle.abort()
        return result

    def _pick(self, handle):
        self.pick_calls += 1
        self.pick_started.set()
        outcome = self.pick_plan.pop(0) if self.pick_plan else 'failure'
        return self._run(handle, outcome, Pick.Result(grasp_mode=handle.request.grasp_mode),
                         'is_holding')

    def _place(self, handle):
        self.place_calls += 1
        outcome = self.place_plan.pop(0) if self.place_plan else 'failure'
        return self._run(handle, outcome, Place.Result(grasp_mode=handle.request.grasp_mode),
                         'is_placed')


class MissionTestCase(unittest.TestCase):
    """Runs missions against the mocks; the test files derive from it."""

    mocks_type = Mocks

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.mocks = cls.mocks_type()
        cls.client = Node('mission_test_client')
        cls.events, cls.statuses = [], []
        cls.client.create_subscription(MissionEvent, '/hl/events', cls.events.append, 50)
        cls.client.create_subscription(MissionStatus, '/hl/mission/status',
                                       cls.statuses.append, 50)
        cls.mission = ActionClient(cls.client, ExecuteMission, '/hl/mission/execute')
        cls.executor = MultiThreadedExecutor(num_threads=6)
        cls.executor.add_node(cls.mocks)
        cls.executor.add_node(cls.client)
        cls.spinner = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.spinner.start()
        assert cls.mission.wait_for_server(timeout_sec=60.0)

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.mocks.destroy_node()
        cls.client.destroy_node()
        rclpy.shutdown()

    def wait(self, condition, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if condition():
                return True
            time.sleep(0.02)
        return condition()

    def send(self, mission_id):
        self.events.clear()
        future = self.mission.send_goal_async(ExecuteMission.Goal(
            mission_id=mission_id, grasp_mode='assisted', object_source='sim_ground_truth'))
        self.assertTrue(self.wait(future.done, 10.0))
        return future.result()

    def finish(self, handle, timeout=30.0):
        future = handle.get_result_async()
        self.assertTrue(self.wait(future.done, timeout), 'mission did not end')
        return future.result().result

    def run_mission(self, mission_id, timeout=30.0, **plan):
        self.mocks.script(**plan)
        handle = self.send(mission_id)
        self.assertTrue(handle.accepted)
        result = self.finish(handle, timeout)
        terminal = 'MISSION_SUCCEEDED' if result.success else 'MISSION_FAILED'
        self.assertTrue(self.wait(lambda: any(
            e.name == terminal and e.mission_id == mission_id for e in self.events), 5.0))
        self.assertTrue(self.wait(lambda: any(
            s.mission_id == mission_id and s.state == result.state for s in self.statuses),
            5.0))
        return result
