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
"""Every fault must name real mission steps and a real failure code, and must repeat exactly."""

import pathlib
import re

from ament_index_python.packages import get_package_share_directory
from hl_gazebo import faults, scenario
import pytest

WAREHOUSE = scenario.load_config('p2_warehouse')


def share(package, path):
    return (pathlib.Path(get_package_share_directory(package)) / path).read_text()


@pytest.mark.parametrize('name', sorted(faults.FAULTS))
def test_steps_and_failure_codes_exist(name):
    fault = faults.FAULTS[name]
    tree = share('hl_orchestration', 'trees/deliver_box.xml')
    codes = share('hl_msgs', 'action/ExecuteMission.action')
    assert all(f'name="{step}"' in tree for step in fault.steps)
    assert fault.expected == faults.SUCCEEDED or re.search(rf'\b{fault.expected}\b', codes)


def test_an_operator_ends_every_stop():
    """The mission waits for ever after an E-stop or a pause, so both need a repair."""
    stops = {name for name, fault in faults.FAULTS.items() if fault.stops}
    assert stops == {'estop', 'odometry_lost'}
    assert all(faults.FAULTS[name].duration > 0.0 for name in stops | {'pause'})


def test_a_seed_repeats_its_fault_and_ten_seeds_meet_every_step():
    assert faults.plan('estop', 3) == faults.plan('estop', 3)
    assert faults.plan('estop', 3)[1] != faults.plan('estop', 13)[1]
    assert {faults.plan('estop', seed)[0] for seed in range(20, 30)} == set(faults.STEPS)


def test_the_wall_leaves_no_way_to_the_truck():
    record = scenario.sample(0, WAREHOUSE)
    x_min, _, x_max, _ = WAREHOUSE[0]['floor']
    (x, y, _), (length, width, _) = faults.WALL['pose'], faults.WALL['size']
    assert (x - length / 2.0, x + length / 2.0) == (x_min, x_max)
    # It stands between the robot, which is still near the table, and its waypoint at the truck.
    assert record.pick_station[1] + 1.0 < y - width / 2.0
    assert y + width / 2.0 < record.place_station[1] - 0.5 - 0.2


def test_the_pallet_stands_in_the_retreat_from_the_table():
    record = scenario.sample(0, WAREHOUSE)
    (x, y, _), (length, width, _) = faults.PALLET['pose'], faults.PALLET['size']
    station = record.pick_station
    assert station[2] == 0.0 and abs(y - station[1]) < width / 2.0
    rear = station[0] - 0.5 - 0.25         # after the retreat; the legs reach 0.25 m back
    assert rear < x + length / 2.0 < station[0] - 0.4
