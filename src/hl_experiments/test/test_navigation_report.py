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
"""The navigation report must measure clearance to the robot's true outline."""

import math
import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))
from navigation_report import measure, summarize  # noqa: E402, I100

BLOCK = ('block', [2.0, 0.0, 0.0], [1.0, 1.0])     # its front side stands at x = 1.5


def walk(*places, arms='home', speed=0.4):
    """Return a track with one sample per second."""
    return [(float(i), *place, speed, 0.0, 0.0, arms) for i, place in enumerate(places)]


def test_clearance_is_measured_from_the_front_of_the_robot():
    result = measure(walk((0.0, 0.0, 0.0), (0.5, 0.0, 0.0)), [BLOCK])
    assert result['clearance_m'] == pytest.approx(1.0 - 0.36)
    assert (result['time_s'], result['path_m']) == (1.0, 0.5)
    assert result['nearest'] == 'block'


def test_a_held_box_comes_closer_than_empty_hands():
    result = measure(walk((0.5, 0.0, 0.0), arms='holding') * 2, [BLOCK])
    assert result['clearance_m'] == pytest.approx(1.0 - 0.54)


def test_the_heading_of_the_robot_and_of_the_object_count():
    sideways = measure(walk((0.5, 0.0, math.pi / 2)) * 2, [BLOCK])
    assert sideways['clearance_m'] == pytest.approx(1.0 - 0.46)
    turned = ('block', [2.0, 0.0, math.pi / 4], [1.0, 1.0])     # a corner points at the robot
    ahead = measure(walk((0.5, 0.0, 0.0)) * 2, [turned])
    assert ahead['clearance_m'] == pytest.approx(1.5 - math.sqrt(0.5) - 0.36, abs=1e-3)


def test_a_contact_has_no_clearance():
    assert measure(walk((1.3, 0.0, 0.0)) * 2, [BLOCK])['clearance_m'] == 0.0


def test_the_summary_keeps_the_worst_walk():
    rows = [{'leg': 'walk_to_table', **measure(walk((0.0, 0.0, 0.0), (x, 0.0, 0.0)), [BLOCK])}
            for x in (0.2, 0.4, 0.9)]
    leg = summarize(rows)['walk_to_table']
    assert leg['walks'] == 3
    assert leg['smallest_clearance_m'] == pytest.approx(0.6 - 0.36)
    assert leg['median_clearance_m'] == pytest.approx(1.1 - 0.36)
