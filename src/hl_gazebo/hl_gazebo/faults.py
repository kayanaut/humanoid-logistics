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
The faults that a delivery must survive: what happens, when, and how the mission must end.

A fault starts at a mission step, after a delay that the seed draws, so a trial can be repeated.
With ten seeds in a row, the faults `estop` and `pause` meet every step of the delivery once.
"""

from dataclasses import dataclass
import random

STEPS = ('walk_to_table', 'approach_box', 'pick', 'leave_table', 'walk_to_truck',
         'approach_slot', 'place', 'leave_truck', 'lower_arms', 'walk_to_start')
MOVING = ('walk_to_table', 'approach_box', 'walk_to_truck', 'approach_slot', 'walk_to_start')
SUCCEEDED = ''

# A wall across the hall, between the robot at the table and the truck.
WALL = {'name': 'fault_wall', 'pose': [1.0, 1.6, 0.0], 'size': [6.0, 0.1, 1.0]}
# A pallet behind the robot at the table, in the way of its retreat. The table stands 2 m from
# the start, and the retreat leads 0.5 m back. It stays: when it leaves, the costmap of Nav2
# keeps it for a long time, because the LiDAR does not look behind the robot (see the recovery
# report).
PALLET = {'name': 'fault_pallet', 'pose': [1.2, 0.0, 0.0], 'size': [0.3, 0.5, 1.0]}


@dataclass(frozen=True)
class Fault:
    action: str               # detector_off, lidar_off, odometry_off, wall, pallet, drop,
    #                           estop or pause
    steps: tuple              # of the mission; the seed picks one
    expected: str             # failure code of the mission, or SUCCEEDED
    delay: tuple = (0.0, 2.0)     # s of simulation time after the start of the step
    duration: float = 0.0     # s of simulation time; 0: until the end
    holding: bool = False     # count the delay from the moment the robot holds the box

    @property
    def stops(self):
        """Whether the fault engages the E-stop, which an operator then has to reset."""
        return self.action in ('estop', 'odometry_off')


FAULTS = {
    'detector_dropout': Fault('detector_off', ('walk_to_table',), SUCCEEDED, duration=35.0),
    'detector_lost': Fault('detector_off', ('walk_to_table',), 'NO_OBJECT'),
    'lidar_dropout': Fault('lidar_off', ('walk_to_truck',), SUCCEEDED, duration=10.0),
    'odometry_lost': Fault('odometry_off', MOVING, SUCCEEDED, duration=10.0),
    'path_blocked_briefly': Fault('wall', ('walk_to_truck',), SUCCEEDED, duration=25.0),
    'path_blocked': Fault('wall', ('walk_to_truck',), 'NAV'),
    'retreat_blocked': Fault('pallet', ('leave_table',), 'APPROACH', delay=(0.0, 0.5)),
    'box_dropped_at_table': Fault('drop', ('pick',), SUCCEEDED, delay=(3.0, 4.0), holding=True),
    'box_dropped': Fault('drop', ('walk_to_truck',), 'DROP', delay=(2.0, 10.0)),
    'estop': Fault('estop', STEPS, SUCCEEDED, duration=5.0),
    'pause': Fault('pause', STEPS, SUCCEEDED, duration=5.0),
}


def plan(name, seed):
    """Return the step of a fault, and the seconds between the start of the step and the fault."""
    fault = FAULTS[name]
    delay = random.Random(f'{name}-{int(seed)}').uniform(*fault.delay)
    return fault.steps[int(seed) % len(fault.steps)], delay
