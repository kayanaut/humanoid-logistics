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
"""The zone of the locomotion skills: what it covers, and what it leaves to the furniture."""

import math

from hl_locomotion_skills.clearance import (MIN_POINTS, nearest_obstacle, StaticMap, to_survey,
                                            zone)
import numpy as np
import pytest


def cluster(x, y, z=0.5, count=MIN_POINTS):
    return np.array([(x + 0.01 * i, y, z) for i in range(count)])


def test_the_zone_grows_by_the_distance_still_to_walk():
    assert zone((0.0, 0.0)) == pytest.approx((-0.40, 0.30, -0.52, 0.52, 0.10, 1.5))
    assert zone((0.5, 0.0))[1] == pytest.approx(0.80)
    assert zone((-0.5, 0.0))[0] == pytest.approx(-0.90)
    assert zone((0.0, 0.2))[3] == pytest.approx(0.62)      # the shift counts up to 0.10 m
    assert zone((0.0, -0.2))[2] == pytest.approx(-0.62)


def test_the_map_explains_the_points_on_its_furniture():
    occupied = np.zeros((20, 20), dtype=bool)
    occupied[5:10, 5:10] = True                       # cells x 0.5 to 1.0 m, y 0.5 to 1.0 m
    furniture = StaticMap(occupied, 0.1, (0.0, 0.0))
    xy = np.array([[0.7, 0.7], [0.45, 0.7], [0.3, 0.7], [-1.0, 0.0], [5.0, 5.0]])
    assert list(furniture.explains(xy)) == [True, True, False, False, False]   # one cell more


def test_a_measured_mark_takes_the_pose_error_out_of_the_furniture():
    surveyed = (1.0, 2.0, math.pi / 2.0)
    measured = (1.12, 1.92, math.pi / 2.0 + 0.05)    # what the estimated pose makes of the mark
    points = np.array([(1.0, 2.0), (1.5, 2.0), (0.6, 2.9)])
    cos, sin = math.cos(0.05), math.sin(0.05)
    seen = (points - surveyed[:2]) @ np.array([[cos, sin], [-sin, cos]]) + measured[:2]
    assert to_survey(seen, surveyed, measured) == pytest.approx(points)


def test_a_known_surface_reaches_farther_but_only_at_its_height():
    occupied = np.zeros((20, 20), dtype=bool)
    occupied[5:10, 5:10] = True                       # cells x 0.5 to 1.0 m, y 0.5 to 1.0 m
    furniture = StaticMap(occupied, 0.1, (0.0, 0.0))
    points = np.array([[0.25, 0.7, 0.75], [0.25, 0.7, 0.5], [0.15, 0.7, 0.75]])
    assert list(furniture.explains(points[:, :2])) == [False, False, False]
    assert list(furniture.carries(points, 0.76)) == [True, False, False]     # three cells more


def test_the_table_edge_ahead_blocks_when_the_map_does_not_explain_it():
    edge = cluster(0.15, 0.0, z=0.78, count=20)
    assert nearest_obstacle(edge, (0.0, 0.0)) is not None   # without the map, it blocks


@pytest.mark.parametrize('point', [(-0.3, 0.0), (0.0, 0.5), (0.0, -0.5), (-0.38, 0.4)])
def test_something_beside_or_behind_the_robot_blocks(point):
    assert nearest_obstacle(cluster(*point), (0.0, 0.0)) is not None


@pytest.mark.parametrize('point', [(-0.6, 0.0), (0.0, 0.7), (0.0, -0.7)])
def test_something_outside_the_zone_does_not_block(point):
    assert nearest_obstacle(cluster(*point), (0.0, 0.0)) is None


def test_the_floor_and_a_few_stray_points_do_not_block():
    assert nearest_obstacle(cluster(-0.3, 0.0, z=0.05), (0.0, 0.0)) is None
    assert nearest_obstacle(cluster(-0.3, 0.0, count=MIN_POINTS - 1), (0.0, 0.0)) is None


def test_the_nearest_point_names_the_distance():
    points = np.vstack([cluster(-0.35, 0.0), cluster(-0.2, 0.3)])
    assert nearest_obstacle(points, (0.0, 0.0)) == pytest.approx((-0.32, 0.0), abs=0.005)
