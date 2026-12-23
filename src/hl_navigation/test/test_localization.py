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
"""The planar scan, the P3 hall map and the AMCL settings that must agree with them."""

import math
import pathlib
import sys

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest
import yaml

PACKAGE = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PACKAGE))

from hl_navigation import floor_map, planar_scan  # noqa: E402, I100

NAV2_P3 = yaml.safe_load((PACKAGE / 'config' / 'nav2_p3.yaml').read_text())
AMCL = NAV2_P3['amcl']['ros__parameters']
P3_WORLD = pathlib.Path(get_package_share_directory('hl_gazebo')) / 'worlds' / 'p3_flat.sdf'


def bin_of(angle, beams):
    angle_min, increment = planar_scan.beam_angles(beams)
    return round((angle - angle_min) / increment)


# -- planar scan -----------------------------------------------------------------------------
def test_each_bearing_keeps_its_nearest_return():
    points = [(3.0, 0.0, 1.0), (2.0, 0.0, 1.0), (0.0, 4.0, 1.0)]
    scan = planar_scan.ranges(points, 360, 0.3, 2.4, 0.3, 30.0)
    assert scan[bin_of(0.0, 360)] == pytest.approx(2.0)
    assert scan[bin_of(math.pi / 2.0, 360)] == pytest.approx(4.0)
    assert np.isinf(scan).sum() == 358


@pytest.mark.parametrize('point', [(2.0, 0.0, 0.1), (2.0, 0.0, 2.6), (0.1, 0.0, 1.0),
                                   (35.0, 0.0, 1.0)])
def test_floor_ceiling_and_out_of_range_returns_leave_the_scan(point):
    assert np.isinf(planar_scan.ranges([point], 360, 0.3, 2.4, 0.3, 30.0)).all()


def test_a_return_straight_behind_lands_in_a_valid_bin():
    scan = planar_scan.ranges([(-2.0, 0.0, 1.0), (-2.0, -1e-9, 1.0)], 360, 0.3, 2.4, 0.3, 30.0)
    assert np.isfinite(scan).sum() in (1, 2)
    assert np.nanmin(scan) == pytest.approx(2.0)


# -- P3 hall map -----------------------------------------------------------------------------
def test_the_p3_map_is_drawn_from_the_p3_world():
    info = yaml.safe_load((PACKAGE / 'maps' / 'p3_hall.yaml').read_text())
    _, size, _, pixels = (PACKAGE / 'maps' / info['image']).read_bytes().split(b'\n', 3)
    width, height = map(int, size.split())
    stored = np.frombuffer(pixels, np.uint8).reshape(height, width)
    bounds = (*info['origin'][:2], info['origin'][0] + width * info['resolution'],
              info['origin'][1] + height * info['resolution'])
    furniture = floor_map.world_furniture(P3_WORLD)
    assert {name.split('_')[0] for name, _, _ in furniture} == {'wall', 'pillar', 'rack'}
    np.testing.assert_array_equal(
        stored, floor_map.draw(bounds, furniture, resolution=info['resolution']))


def test_the_routes_keep_clear_of_every_landmark():
    """The P3 course, the station route and its diagonals pass 1.5 m or more from a landmark."""
    route = ((0.0, 0.0), (5.0, 0.0), (5.0, 5.0), (0.0, 5.0), (0.0, 0.0), (5.0, 5.0))
    samples = [np.add(a, np.multiply(t, np.subtract(b, a)))
               for a, b in zip(route, route[1:]) for t in np.linspace(0.0, 1.0, 51)]
    for name, (x, y, yaw), (length, width) in floor_map.world_furniture(P3_WORLD):
        for px, py in samples:
            ahead = math.cos(yaw) * (px - x) + math.sin(yaw) * (py - y)
            aside = -math.sin(yaw) * (px - x) + math.cos(yaw) * (py - y)
            gap = math.hypot(max(abs(ahead) - length / 2.0, 0.0),
                             max(abs(aside) - width / 2.0, 0.0))
            assert gap >= 1.5, name


# -- AMCL settings ---------------------------------------------------------------------------
def test_amcl_reads_the_scan_of_the_lidar_filter_in_the_frames_of_nav2():
    assert "'/hl/navigation/scan'" in (PACKAGE / 'scripts' / 'lidar_filter.py').read_text()
    assert AMCL['scan_topic'] == '/hl/navigation/scan'
    global_costmap = NAV2_P3['global_costmap']['global_costmap']['ros__parameters']
    assert AMCL['global_frame_id'] == global_costmap['global_frame']
    assert AMCL['base_frame_id'] == global_costmap['robot_base_frame']
    assert AMCL['odom_frame_id'] == \
        NAV2_P3['local_costmap']['local_costmap']['ros__parameters']['global_frame']


def test_amcl_starts_where_the_robot_spawns_and_publishes_map_to_odom():
    assert AMCL['set_initial_pose'] and AMCL['tf_broadcast']
    assert AMCL['initial_pose'] == {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0}


@pytest.mark.parametrize('config', ['nav2.yaml', 'nav2_p3.yaml'])
def test_the_lifecycle_manager_takes_its_nodes_from_the_server_process(config):
    nav2 = yaml.safe_load((PACKAGE / 'config' / config).read_text())
    assert 'node_names' not in nav2['lifecycle_manager_navigation']['ros__parameters']
