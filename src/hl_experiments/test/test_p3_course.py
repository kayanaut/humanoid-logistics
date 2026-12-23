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

import argparse
import math
import pathlib
import sys

import pytest
import yaml

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))
from p3_course import (  # noqa: E402, I100, I101
    arrival, ARRIVAL_TOLERANCE_M, ARRIVAL_YAW_TOLERANCE_RAD, course_summary, DEFAULT_COURSE,
    parse_waypoint, station_goals)

SOURCE = pathlib.Path(__file__).resolve().parents[2]
STATIONS = SOURCE / 'hl_gazebo' / 'config' / 'p3_stations.yaml'


def test_default_course_is_twenty_metres_with_four_turns():
    distance, turns = course_summary(DEFAULT_COURSE)
    assert distance == pytest.approx(20.0)
    assert turns == 4


def test_waypoint_parser_keeps_metres_and_radians():
    assert parse_waypoint('1.5,-2,0.25') == (1.5, -2.0, 0.25)


def test_waypoint_parser_rejects_non_finite_values():
    with pytest.raises(argparse.ArgumentTypeError):
        parse_waypoint('nan,0,0')


def test_station_goals_stand_in_front_of_each_station_and_return_to_start():
    goals = station_goals(yaml.safe_load(STATIONS.read_text()), 0.5)
    expected = ((5.0, 0.0, 0.0), (5.0, 5.0, math.pi / 2.0), (0.0, 0.0, -math.pi / 2.0))
    for goal, want in zip(goals, expected, strict=True):
        assert goal == pytest.approx(want, abs=1e-6)


def test_arrival_accepts_a_pose_inside_both_tolerances():
    result = arrival((5.0, 5.0, math.pi), (5.2, 5.1, -math.pi + 0.1))
    assert result['arrival_position_error_m'] == pytest.approx(math.hypot(0.2, 0.1))
    assert result['arrival_yaw_error_rad'] == pytest.approx(0.1)
    assert result['arrived']


@pytest.mark.parametrize('pose', [(5.0 + ARRIVAL_TOLERANCE_M + 0.01, 5.0, 0.0),
                                  (5.0, 5.0, ARRIVAL_YAW_TOLERANCE_RAD + 0.01)])
def test_arrival_rejects_a_pose_outside_either_tolerance(pose):
    assert not arrival((5.0, 5.0, 0.0), pose)['arrived']
