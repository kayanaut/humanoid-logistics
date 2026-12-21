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
"""Every node ends in time and with the right exit code, even if its teardown blocks."""

import signal
import subprocess
import sys
import time

from hl_common.node_main import TEARDOWN
import pytest

NODE = """
import ctypes
from hl_common.node_main import run
from rclpy.node import Node


class Probe(Node):

    def __init__(self):
        super().__init__('probe')
        self.create_timer(0.1, self.tick)

    def tick(self):
        print('ready', flush=True)
        {tick}

    def destroy_node(self):
        {destroy}
        super().destroy_node()


run(Probe, threads={threads})
"""
BLOCK = 'ctypes.PyDLL(None).sleep(60)'      # PyDLL keeps the interpreter lock, like rclpy


def start(tick='pass', destroy='pass', threads=1):
    process = subprocess.Popen(
        [sys.executable, '-c', NODE.format(tick=tick, destroy=destroy, threads=threads)],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    assert process.stdout.readline() == 'ready\n', process.stderr.read()
    return process


@pytest.mark.parametrize('threads', [1, 4])
@pytest.mark.parametrize('number', [signal.SIGINT, signal.SIGTERM])
def test_a_signal_ends_the_node_cleanly(number, threads):
    process = start(threads=threads)
    process.send_signal(number)
    _, errors = process.communicate(timeout=10)
    assert process.returncode == 0, errors
    assert 'Traceback' not in errors and 'Timeout' not in errors


@pytest.mark.parametrize('threads', [1, 4])
def test_a_blocked_teardown_ends_in_time_and_says_where(threads):
    process = start(destroy=BLOCK, threads=threads)
    process.send_signal(signal.SIGINT)
    began = time.monotonic()
    _, errors = process.communicate(timeout=10)
    assert process.returncode == 0, errors
    assert time.monotonic() - began < TEARDOWN + 1.0
    assert 'in destroy_node' in errors


def test_an_error_in_a_callback_ends_the_node_with_an_error():
    process = start(tick="raise RuntimeError('broken')")
    _, errors = process.communicate(timeout=10)
    assert process.returncode == 1
    assert 'broken' in errors


def test_an_error_stays_an_error_when_the_teardown_blocks():
    process = start(tick="raise RuntimeError('broken')", destroy=BLOCK)
    process.communicate(timeout=10)
    assert process.returncode == 1
