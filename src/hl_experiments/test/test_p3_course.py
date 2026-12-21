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
import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))
from p3_course import DEFAULT_COURSE, course_summary, parse_waypoint  # noqa: E402, I100, I101


def test_default_course_is_twenty_metres_with_four_turns():
    distance, turns = course_summary(DEFAULT_COURSE)
    assert distance == pytest.approx(20.0)
    assert turns == 4


def test_waypoint_parser_keeps_metres_and_radians():
    assert parse_waypoint('1.5,-2,0.25') == (1.5, -2.0, 0.25)


def test_waypoint_parser_rejects_non_finite_values():
    with pytest.raises(argparse.ArgumentTypeError):
        parse_waypoint('nan,0,0')
