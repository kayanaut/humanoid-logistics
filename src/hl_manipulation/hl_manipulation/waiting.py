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
"""Blocking waits of the skill server: start-up uses real time, the robot uses simulation time."""

import time

import rclpy

from .deadline import Deadline

# What a skill may fail with; a cancel is an asyncio.CancelledError instead.
SKILL_ERRORS = (RuntimeError, TimeoutError)


def wait_for(predicate, description, timeout=30.0):
    """Wait for something to start up: real time decides."""
    deadline = time.monotonic() + timeout
    while rclpy.ok() and not predicate():
        if time.monotonic() > deadline:
            raise TimeoutError(f'timed out waiting for {description}')
        time.sleep(0.05)


def wait_in_simulation(clock, predicate, description, timeout):
    """Wait for something that happens in the simulation: simulation time decides."""
    deadline = Deadline(clock, timeout)
    while rclpy.ok() and not predicate():
        if deadline.expired():
            raise TimeoutError(f'timed out waiting for {description}: {deadline.describe()}')
        time.sleep(0.02)


def call_service(client, request, timeout=10.0):
    """Return the response of a service call, or raise after `timeout` seconds of real time."""
    deadline = time.monotonic() + timeout
    while not client.service_is_ready():
        if time.monotonic() > deadline:
            raise TimeoutError(f'{client.srv_name} is unavailable')
        time.sleep(0.05)
    future = client.call_async(request)
    while not future.done():
        if time.monotonic() > deadline:
            raise TimeoutError(f'{client.srv_name} did not answer')
        time.sleep(0.02)
    response = future.result()
    if response is None:
        raise RuntimeError(f'{client.srv_name} returned no response')
    return response
