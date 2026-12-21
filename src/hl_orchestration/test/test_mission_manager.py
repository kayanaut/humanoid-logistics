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
import os
import struct
import sys
import time

from hl_msgs.msg import MissionStatus
from launch import LaunchDescription
from launch_ros.actions import Node as LaunchNode
import launch_testing.actions
import pytest
from std_msgs.msg import Bool

sys.path.insert(0, os.path.dirname(__file__))
from mission_mocks import MissionTestCase  # noqa: E402, I100

GROOT_PORT = 1767


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        LaunchNode(package='hl_orchestration', executable='mission_manager', output='screen',
                   parameters=[{'groot_enabled': True, 'groot_port': GROOT_PORT}]),
        launch_testing.actions.ReadyToTest(),
    ])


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


class TestMissionManager(MissionTestCase):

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
        """The mission waits; a cancel ends it, and no new one starts while the lock holds."""
        self.mocks.script(pick=['hang'])
        handle = self.send('estop')
        self.assertTrue(handle.accepted)
        self.assertTrue(self.wait(self.mocks.pick_started.is_set, 30.0))
        self.mocks.estop_pub.publish(Bool(data=True))
        self.assertTrue(self.wait(lambda: self.mocks.cancels == 1, 5.0))
        self.assertTrue(self.wait(
            lambda: self.statuses[-1].state == MissionStatus.PAUSED, 5.0))
        handle.cancel_goal_async()
        self.assertEqual(self.finish(handle).state, MissionStatus.CANCELED)
        refused = self.send('while_latched')
        self.assertFalse(refused.accepted)
        self.mocks.estop_pub.publish(Bool(data=False))
        time.sleep(0.5)
        self.assertEqual(self.mocks.pick_calls, 1)

    def test_09_missing_detection_fails_after_retries(self):
        # Let an empty /hl/objects message replace the last detection in the mission cache.
        self.mocks.script(detect=False)
        time.sleep(0.5)
        result = self.run_mission('no_detection', timeout=90.0, detect=False)
        self.assertEqual(result.state, MissionStatus.FAILED)
        self.assertIn('no fresh object detection', result.failure_reason)
        self.assertEqual(self.mocks.pick_calls, 0)
