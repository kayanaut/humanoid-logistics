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
Every mission ends in a defined state (issue #6, architecture §9.3), without Gazebo.

The real mission_manager binary runs its behaviour tree against scripted mocks: a latched
scenario record, /hl/objects, the Pick and Place action servers and the latched E-stop topic.
Each case checks the terminal state, its reason and the terminal event. One case reads the
running tree over the Groot2 protocol, as the Groot2 monitor does.
"""

import ctypes
import ctypes.util
import struct
import threading
import time
import unittest

from geometry_msgs.msg import Vector3
from hl_msgs.action import ExecuteMission, Pick, Place
from hl_msgs.msg import MissionEvent, MissionStatus
from launch import LaunchDescription
from launch_ros.actions import Node as LaunchNode
import launch_testing.actions
import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from vision_msgs.msg import Detection3D, Detection3DArray

GROOT_PORT = 1767
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
SCENARIO = 'seed: 0\nslot_pose: [-0.1, -0.29, 0.7, -1.57]\nbox:\n  size: [0.3, 0.2, 0.2]\n'


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        LaunchNode(package='hl_orchestration', executable='mission_manager', output='screen',
                   parameters=[{'groot_enabled': True, 'groot_port': GROOT_PORT}]),
        launch_testing.actions.ReadyToTest(),
    ])


class Mocks(Node):
    """Scripted Pick and Place servers, detections, scenario record and E-stop lock."""

    def __init__(self):
        super().__init__('mission_mocks')
        group = ReentrantCallbackGroup()
        self.pick_plan, self.place_plan = [], []
        self.pick_calls = self.place_calls = self.cancels = 0
        self.pick_started = threading.Event()
        self.detect = True
        self.scenario_pub = self.create_publisher(String, '/hl/sim/scenario', LATCHED)
        self.scenario_pub.publish(String(data=SCENARIO))
        self.estop_pub = self.create_publisher(Bool, '/hl/safety/estop', LATCHED)
        self.estop_pub.publish(Bool(data=False))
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

    def _publish_objects(self):
        array = Detection3DArray()
        array.header.frame_id = 'map'
        array.header.stamp = self.get_clock().now().to_msg()
        if self.detect:
            detection = Detection3D()
            detection.bbox.center.position.x = 0.28
            detection.bbox.center.position.z = 0.88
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
            handle.succeed()
        elif outcome == 'unverified':
            result.success = True
            handle.succeed()
        elif outcome == 'abort':
            handle.abort()
        else:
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


def groot2_full_tree(port, timeout_ms=3000):
    """Request the tree XML over the Groot2 protocol (a ZMQ REQ socket through libzmq)."""
    zmq = ctypes.CDLL(ctypes.util.find_library('zmq') or 'libzmq.so.5')
    zmq.zmq_ctx_new.restype = ctypes.c_void_p
    zmq.zmq_socket.restype = ctypes.c_void_p
    zmq.zmq_socket.argtypes = [ctypes.c_void_p, ctypes.c_int]
    zmq.zmq_connect.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
    zmq.zmq_setsockopt.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p,
                                   ctypes.c_size_t]
    zmq.zmq_getsockopt.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p,
                                   ctypes.POINTER(ctypes.c_size_t)]
    zmq.zmq_send.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_size_t, ctypes.c_int]
    zmq.zmq_recv.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_int]
    zmq.zmq_close.argtypes = [ctypes.c_void_p]
    zmq.zmq_ctx_term.argtypes = [ctypes.c_void_p]
    req, rcvtimeo, linger, rcvmore = 3, 27, 17, 13
    context = zmq.zmq_ctx_new()
    socket = zmq.zmq_socket(context, req)
    for option, value in ((rcvtimeo, timeout_ms), (linger, 0)):
        number = ctypes.c_int(value)
        zmq.zmq_setsockopt(socket, option, ctypes.byref(number), ctypes.sizeof(number))
    try:
        assert zmq.zmq_connect(socket, f'tcp://127.0.0.1:{port}'.encode()) == 0
        request_id = 0x484c3031
        header = struct.pack('<BBI', 2, ord('T'), request_id)
        assert zmq.zmq_send(socket, header, len(header), 0) == len(header)
        parts = []
        buffer = ctypes.create_string_buffer(1 << 20)
        while True:
            size = zmq.zmq_recv(socket, buffer, len(buffer), 0)
            if size < 0:
                raise TimeoutError('no Groot2 reply')
            parts.append(buffer.raw[:size])
            more = ctypes.c_int(0)
            length = ctypes.c_size_t(ctypes.sizeof(more))
            zmq.zmq_getsockopt(socket, rcvmore, ctypes.byref(more), ctypes.byref(length))
            if not more.value:
                break
    finally:
        zmq.zmq_close(socket)
        zmq.zmq_ctx_term(context)
    protocol, kind, reply_id = struct.unpack('<BBI', parts[0][:6])
    assert (protocol, chr(kind), reply_id) == (2, 'T', request_id), parts[0]
    return parts[1].decode()


class TestMissionManager(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.mocks = Mocks()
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

    def test_01_success(self):
        result = self.run_mission('success', pick=['ok'], place=['ok'])
        self.assertTrue(result.success)
        self.assertEqual(result.state, MissionStatus.SUCCEEDED)
        self.assertEqual(result.grasp_mode, 'assisted')

    def test_02_pick_retry_recovers(self):
        result = self.run_mission('pick_retry', pick=['failure', 'ok'], place=['ok'])
        self.assertEqual(result.state, MissionStatus.SUCCEEDED)
        self.assertEqual(self.mocks.pick_calls, 2)

    def test_03_pick_fails_twice(self):
        result = self.run_mission('pick_fails', pick=['failure', 'failure'], place=['ok'])
        self.assertEqual(result.state, MissionStatus.FAILED)
        self.assertEqual(result.failure_reason, 'mock failure')
        self.assertEqual((self.mocks.pick_calls, self.mocks.place_calls), (2, 0))

    def test_04_unverified_hold_fails(self):
        result = self.run_mission('not_holding', pick=['unverified', 'unverified'])
        self.assertEqual(result.state, MissionStatus.FAILED)
        self.assertIn('is_holding', result.failure_reason)

    def test_05_unverified_place_fails(self):
        result = self.run_mission('not_placed', pick=['ok'], place=['unverified', 'unverified'])
        self.assertEqual(result.state, MissionStatus.FAILED)
        self.assertIn('is_placed', result.failure_reason)
        self.assertEqual(self.mocks.place_calls, 2)

    def test_06_aborted_server_fails(self):
        result = self.run_mission('aborted', pick=['abort', 'abort'])
        self.assertEqual(result.state, MissionStatus.FAILED)
        self.assertTrue(result.failure_reason)

    def test_07_cancel_and_groot2(self):
        self.mocks.script(pick=['hang'])
        handle = self.send('cancel')
        self.assertTrue(handle.accepted)
        self.assertTrue(self.wait(self.mocks.pick_started.is_set, 30.0))
        tree = groot2_full_tree(GROOT_PORT)
        self.assertIn('StationaryMission', tree)
        self.assertIn('Pick', tree)
        cancel = handle.cancel_goal_async()
        self.assertTrue(self.wait(cancel.done, 10.0))
        result = self.finish(handle)
        self.assertEqual(result.state, MissionStatus.CANCELED)
        self.assertGreaterEqual(self.mocks.cancels, 1)

    def test_08_estop_during_pick(self):
        self.mocks.script(pick=['hang'])
        handle = self.send('estop')
        self.assertTrue(handle.accepted)
        self.assertTrue(self.wait(self.mocks.pick_started.is_set, 30.0))
        self.mocks.estop_pub.publish(Bool(data=True))
        result = self.finish(handle)
        self.assertEqual(result.state, MissionStatus.FAILED)
        self.assertEqual(result.failure_reason, 'E-stop engaged')
        self.assertGreaterEqual(self.mocks.cancels, 1)
        refused = self.send('while_latched')
        self.assertFalse(refused.accepted)
        self.mocks.estop_pub.publish(Bool(data=False))
        time.sleep(0.5)

    def test_09_missing_detection_fails_after_retries(self):
        # Let an empty /hl/objects message replace the last detection in the mission cache.
        self.mocks.script(detect=False)
        time.sleep(0.5)
        result = self.run_mission('no_detection', timeout=90.0, detect=False)
        self.assertEqual(result.state, MissionStatus.FAILED)
        self.assertIn('no fresh object detection', result.failure_reason)
        self.assertEqual(self.mocks.pick_calls, 0)
