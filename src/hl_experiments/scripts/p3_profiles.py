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
# One direction at a time, for the P4 payload sweep: Nav2's forward, backward and turn limits.
# Sideways is the velocity gate's cap of 0.2 m/s, of which the policy reaches about half.
ENVELOPE = [
    (5.0, 'stand', 0.0, 0.0),
    (10.0, 'forward', 0.4, 0.0),
    (5.0, 'stop_1', 0.0, 0.0),
    (10.0, 'backward', -0.2, 0.0),
    (5.0, 'stop_2', 0.0, 0.0),
    (10.0, 'left', 0.0, 0.0),
    (5.0, 'stop_3', 0.0, 0.0),
    (10.0, 'right', 0.0, 0.0),
    (5.0, 'stop_4', 0.0, 0.0),
    (10.0, 'turn_left', 0.0, 0.3),
    (10.0, 'turn_right', 0.0, -0.3),
    (10.0, 'final_stop', 0.0, 0.0),
]
# Small sideways commands, each one from a standstill: where does the walking policy start to move?
# Measured on 2026-12-25: not at 0.15 m/s or less; at 0.2 m/s it reaches 0.08-0.11 m/s.
SIDEWAYS_SPEEDS_M_S = (0.05, 0.1, 0.15, 0.2)
SIDEWAYS_STEP = [(5.0, 'stand', 0.0, 0.0)]
for _speed in SIDEWAYS_SPEEDS_M_S:
    for _side in ('left', 'right'):
        SIDEWAYS_STEP += [(10.0, f'{_side}_{_speed:g}', 0.0, 0.0),
                          (4.0, f'stop_{_side}_{_speed:g}', 0.0, 0.0)]
# Sideways speed [m/s] of the stages that have one.
LATERAL_M_S = {'left': 0.2, 'right': -0.2,
               **{f'left_{speed:g}': speed for speed in SIDEWAYS_SPEEDS_M_S},
               **{f'right_{speed:g}': -speed for speed in SIDEWAYS_SPEEDS_M_S}}

# Short commands from a standstill: how far does one go? The walking approach corrects its parking
# error with such pulses. The long stand at the end measures the drift while the arms would work.
PULSE_DURATIONS_S = (0.4, 0.8, 1.6)
PULSE_STEP = [(5.0, 'stand', 0.0, 0.0)]
for _duration in PULSE_DURATIONS_S:
    for _axis, _vx, _wz, _vy in (('forward', 0.2, 0.0, 0.0), ('backward', -0.2, 0.0, 0.0),
                                 ('left', 0.0, 0.0, 0.2), ('right', 0.0, 0.0, -0.2),
                                 ('turn_left', 0.0, 0.2, 0.0), ('turn_right', 0.0, -0.2, 0.0)):
        _name = f'{_axis}_pulse_{_duration:g}'
        PULSE_STEP += [(_duration, _name, _vx, _wz), (4.0, f'stop_{_name}', 0.0, 0.0)]
        if _vy:
            LATERAL_M_S[_name] = _vy
PULSE_STEP.append((30.0, 'long_stand', 0.0, 0.0))


PROFILES = {
    'pilot': PILOT,
    'reference': REFERENCE,
    'velocity_step': VELOCITY_STEP,
    'velocity_ramp': VELOCITY_RAMP,
    'turn_step': TURN_STEP,
    'envelope': ENVELOPE,
    'sideways_step': SIDEWAYS_STEP,
    'pulse_step': PULSE_STEP,
}
# The profiles that start on the pelvis support and release it.
RELEASING = tuple(name for name in PROFILES if name != 'reference')


def stage_at(schedule, elapsed_s):
    """Return the active stage and its start time from a simulated-time schedule."""
    cursor = 0.0
    for duration, name, vx, wz in schedule:
        if elapsed_s < cursor + duration:
            return name, vx, wz, cursor
        cursor += duration
    return 'complete', 0.0, 0.0, cursor
