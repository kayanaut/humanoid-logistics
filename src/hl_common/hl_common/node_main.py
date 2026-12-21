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
The start and the stop of every long-running Python node.

A node finishes its current callback after SIGINT, and then deletes itself. Fast DDS sometimes
blocks forever while it deletes a service, and takes the Python interpreter with it. So the
process ends after TEARDOWN seconds in any case, and logs where it was blocked.
"""

import ctypes
import faulthandler
import signal
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions

TEARDOWN = 3.0      # s; ros2 launch sends SIGTERM 5 s after SIGINT
SIGEV_THREAD = 2    # <signal.h>: a timer that calls a function in a new thread


class SigEvent(ctypes.Structure):
    """The struct sigevent of Linux, 64 bytes."""

    _fields_ = [('value', ctypes.c_void_p), ('signo', ctypes.c_int), ('notify', ctypes.c_int),
                ('function', ctypes.c_void_p), ('attributes', ctypes.c_void_p),
                ('padding', ctypes.c_char * 32)]


class TimerSpec(ctypes.Structure):
    """The struct itimerspec: the interval and the first expiry, each in s and ns."""

    _fields_ = [('interval_s', ctypes.c_long), ('interval_ns', ctypes.c_long),
                ('first_s', ctypes.c_long), ('first_ns', ctypes.c_long)]


def end_within(seconds, code):
    """
    End this process with the exit code after some seconds, unless it ends by itself before.

    A Python timer would not do: the blocked call holds the interpreter lock. This timer belongs to
    the C library and calls _exit(code) without Python.
    """
    faulthandler.dump_traceback_later(0.8 * seconds)
    libc = ctypes.CDLL(None, use_errno=True)
    event = SigEvent(value=code, notify=SIGEV_THREAD,
                     function=ctypes.cast(libc._exit, ctypes.c_void_p).value)
    timer = ctypes.c_void_p()
    after = TimerSpec(first_s=int(seconds), first_ns=int(seconds % 1 * 1e9))
    if (libc.timer_create(time.CLOCK_MONOTONIC, ctypes.byref(event), ctypes.byref(timer)) or
            libc.timer_settime(timer, 0, ctypes.byref(after), None)):
        raise OSError(ctypes.get_errno(), 'cannot limit the time of the teardown')


def run(node_class, threads=1):
    """Run a node until SIGINT or SIGTERM. An error in a callback ends it with exit code 1."""
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGTERM)
    node = node_class()
    executor = (MultiThreadedExecutor(num_threads=threads) if threads > 1
                else rclpy.get_global_executor())
    executor.add_node(node)
    code = 1
    try:
        while rclpy.ok() and not stop.is_set():
            executor.spin_once(timeout_sec=0.1)
        code = 0
    except ExternalShutdownException:
        code = 0
    except (RuntimeError, TypeError):
        # A queued callback can still wake up after SIGTERM has shut down the ROS context.
        if rclpy.ok():
            raise
        code = 0
    finally:
        end_within(TEARDOWN, code)
        executor.remove_node(node)
        if threads > 1:
            executor.shutdown(timeout_sec=TEARDOWN, wait_for_threads=True)
        node.destroy_node()
        rclpy.try_shutdown()
