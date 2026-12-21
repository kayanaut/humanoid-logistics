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

"""Pure P3 velocity profiles used by the command runner and its tests."""

REFERENCE = [
    (10.0, 'stand', 0.0, 0.0),
    (20.0, 'forward', 0.25, 0.0),
    (10.0, 'stop_after_walk', 0.0, 0.0),
    (10.0, 'turn', 0.0, 0.2),
    (10.0, 'final_stop', 0.0, 0.0),
]
PILOT = [
    (30.0, 'unsupported_stand', 0.0, 0.0),
    (20.0, 'forward_5m', 0.25, 0.0),
    (10.0, 'controlled_stop', 0.0, 0.0),
]
VELOCITY_STEP = [
    (5.0, 'stand', 0.0, 0.0),
    (8.0, 'step_0p1', 0.1, 0.0),
    (8.0, 'step_0p2', 0.2, 0.0),
    (8.0, 'step_0p3', 0.3, 0.0),
    (8.0, 'step_0p4', 0.4, 0.0),
    (8.0, 'controlled_stop', 0.0, 0.0),
    (8.0, 'yaw_step_0p2', 0.0, 0.2),
    (7.0, 'final_stop', 0.0, 0.0),
]
VELOCITY_RAMP = [
    (5.0, 'stand', 0.0, 0.0),
    (20.0, 'ramp_up', 0.0, 0.0),
    (10.0, 'hold_0p4', 0.4, 0.0),
    (15.0, 'ramp_down', 0.4, 0.0),
    (5.0, 'controlled_stop', 0.0, 0.0),
    (5.0, 'yaw_step_0p2', 0.0, 0.2),
]
TURN_STEP = [
    (5.0, 'stand', 0.0, 0.0),
    (10.0, 'turn_0p1', 0.0, 0.1),
    (5.0, 'settle_0p1', 0.0, 0.0),
    (10.0, 'turn_0p2', 0.0, 0.2),
    (5.0, 'settle_0p2', 0.0, 0.0),
    (10.0, 'turn_0p3', 0.0, 0.3),
    (5.0, 'settle_0p3', 0.0, 0.0),
    (10.0, 'final_stop', 0.0, 0.0),
]


PROFILES = {
    'pilot': PILOT,
    'reference': REFERENCE,
    'velocity_step': VELOCITY_STEP,
    'velocity_ramp': VELOCITY_RAMP,
    'turn_step': TURN_STEP,
}


def stage_at(schedule, elapsed_s):
    """Return the active stage and its start time from a simulated-time schedule."""
    cursor = 0.0
    for duration, name, vx, wz in schedule:
        if elapsed_s < cursor + duration:
            return name, vx, wz, cursor
        cursor += duration
    return 'complete', 0.0, 0.0, cursor
