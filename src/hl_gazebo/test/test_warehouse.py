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
"""The P2 warehouse: every draw stays in the measured work space, and the walks stay clear."""

import math
import pathlib
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest

PACKAGE = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PACKAGE))

from hl_gazebo import scenario  # noqa: E402, I100

CONFIG = scenario.load_config('p2_warehouse', PACKAGE)
CELL, BOXES = CONFIG
SEEDS = range(1000)
TURNING_RADIUS = 0.50    # m, robot with a box held 0.30 m ahead: hypot(0.45, 0.20)


@pytest.fixture(scope='module')
def samples():
    return [scenario.sample(seed, CONFIG) for seed in SEEDS]


def in_station(station, pose):
    """Convert a world pose [x, y, z, yaw] to the frame of a station."""
    dx, dy = pose[0] - station[0], pose[1] - station[1]
    cos, sin = math.cos(station[2]), math.sin(station[2])
    return (cos * dx + sin * dy, -sin * dx + cos * dy, pose[2], pose[3] - station[2])


def within(value, bounds, tol=2e-4):
    return bounds[0] - tol <= value <= bounds[1] + tol


def test_boxes_and_slots_stay_in_the_measured_work_space(samples):
    """The bounds are those of the pick and place sweeps (p2_parking_tolerance.md)."""
    for record in samples:
        x, y, z, yaw = in_station(record.pick_station, record.box.pose)
        assert within(x, (0.30, 0.325)) and within(y, (-0.15, 0.15))
        assert within(math.degrees(yaw), (-12.0, 12.0), 0.02)
        assert z == pytest.approx(record.table_top + record.box.size[2] / 2.0, abs=2e-4)
        slot_x, slot_y, slot_z, slot_yaw = in_station(record.place_station, record.slot_pose)
        assert slot_x == pytest.approx(0.33, abs=2e-4) and within(slot_y, (-0.20, 0.20))
        assert slot_z == pytest.approx(record.shelf_top + record.box.size[2] / 2.0, abs=2e-4)
        assert slot_yaw == pytest.approx(yaw, abs=2e-4)     # the box turns with the robot
        assert within(record.shelf_top, (0.75, 0.85))
    assert len({record.slot for record in samples}) == len(CELL['shelf']['slots'])


def test_start_pose_comes_from_the_scenario(samples):
    assert samples[0].start_pose == [0.0, 0.0, 0.0]
    assert samples[0].name == 'p2_warehouse'


def test_the_walking_robot_gets_the_same_scenes_with_lighter_boxes(samples):
    walking = scenario.load_config('p4_warehouse', PACKAGE)
    assert walking[0]['station_distance'] > CELL['station_distance']
    changed = dict.fromkeys(
        ('name', 'viewing_distance', 'checking_distance', 'station_distance', 'box'))
    assert {**walking[0], **changed} == {**CELL, **changed}
    for record in samples[:100]:
        lighter = scenario.sample(record.seed, walking)
        assert lighter.name == 'p4_warehouse'
        assert 0.5 <= lighter.box.mass <= 1.0
        lighter.name, lighter.box.mass = record.name, record.box.mass
        assert lighter == record


def waypoints(distance=CELL['station_distance']):
    """Return the corner points of the mission: start, in front of the table and of the truck."""
    start, pick, place = scenario.station_poses(CELL)
    fronts = [(s[0] - distance * math.cos(s[2]), s[1] - distance * math.sin(s[2]))
              for s in (pick, place)]
    return [(start[0], start[1]), *fronts], (pick, place)


def distance_to_furniture(point, station, y_bounds, depth):
    x, y, _, _ = in_station(station, (*point, 0.0, 0.0))
    front = CELL['table']['front_x']
    return math.hypot(max(front - x, x - front - depth, 0.0),
                      max(y_bounds[0] - y, y - y_bounds[1], 0.0))


@pytest.mark.parametrize('scene', ['p2_warehouse', 'p4_warehouse'])
def test_there_is_room_to_turn_with_a_box_on_every_direct_way(scene):
    """Without obstacles Nav2 has an easy task: the straight line between two stations is free."""
    corners, (pick, place) = waypoints(
        scenario.load_config(scene, PACKAGE)[0]['station_distance'])
    table, truck = CELL['table'], CELL['shelf']
    assert truck['front_x'] == table['front_x']
    for (ax, ay), (bx, by) in zip(corners, corners[1:]):
        for i in range(101):
            point = (ax + (bx - ax) * i / 100, ay + (by - ay) * i / 100)
            assert distance_to_furniture(point, pick, (table['y_min'], table['y_max']),
                                         table['depth']) > TURNING_RADIUS
            assert distance_to_furniture(point, place, (-truck['width'] / 2, truck['width'] / 2),
                                         truck['depth']) > TURNING_RADIUS


def test_obstacles_stand_in_the_way_but_leave_one():
    """They must not touch a waypoint, where the robot turns, nor the furniture."""
    corners, _ = waypoints()
    seen = set()
    for seed in range(200):
        record = scenario.sample(seed, CONFIG)
        box = record.box
        obstacles = scenario.sample_obstacles(seed, 2, CONFIG, record)
        assert obstacles == scenario.sample_obstacles(seed, 2, CONFIG, record)
        assert obstacles[:1] == scenario.sample_obstacles(seed, 1, CONFIG, record)
        assert scenario.sample(seed, CONFIG).box == box
        seen.add(tuple(obstacles[0]['pose']))
        for obstacle in obstacles:
            x, y, _ = obstacle['pose']
            radius = math.hypot(*obstacle['size'][:2]) / 2.0
            assert all(math.dist((x, y), corner) > radius + TURNING_RADIUS for corner in corners)
            for _, (cx, cy, yaw), size in scenario.furniture(CONFIG, record):
                dx, dy = x - cx, y - cy
                ahead = abs(math.cos(yaw) * dx + math.sin(yaw) * dy) - size[0] / 2.0
                aside = abs(-math.sin(yaw) * dx + math.cos(yaw) * dy) - size[1] / 2.0
                assert math.hypot(max(ahead, 0.0), max(aside, 0.0)) > radius
    assert len(seen) == 200


def test_the_seed_draws_the_light_and_nothing_else(tmp_path):
    ranges = CELL['lighting']
    darkest, brightest = (edge(ranges['ambient']) + edge(ranges['sun']) for edge in (min, max))
    levels = []
    for seed in range(200):
        light = scenario.sample_lighting(seed, CONFIG)
        assert light == scenario.sample_lighting(seed, CONFIG)
        assert math.hypot(*light['direction']) == pytest.approx(1.0, abs=0.01)
        assert light['direction'][2] < -0.4       # the sun never shines from below
        levels.append(light['ambient'] + light['sun'])
    assert darkest <= min(levels) < darkest + 0.2 and brightest - 0.2 < max(levels) <= brightest
    fixed, varied = (scenario.write(0, tmp_path / kind, 'p2_warehouse', PACKAGE, lighting=kind)
                     for kind in ('fixed', 'varied'))
    assert fixed[1].lighting == scenario.LIGHTING != varied[1].lighting
    varied[1].lighting = fixed[1].lighting
    assert fixed[1] == varied[1]


def test_world_contents(tmp_path):
    record = scenario.sample(3, CONFIG)
    world = ET.fromstring(scenario.render_world(record, CONFIG, tmp_path)).find('world')
    models = {model.get('name') for model in world.findall('model')}
    assert {'ground_plane', 'table', 'truck_shelf', 'dock_leveler', 'box'} <= models
    assert not any(name.startswith('obstacle') for name in models)


def test_the_dock_leveler_lies_flush_in_front_of_the_truck(tmp_path):
    record = scenario.sample(3, CONFIG)
    ((_, (x, y, yaw), (length, width)),) = scenario.floor_marks(CONFIG, record)
    truck = next(item for item in scenario.furniture(CONFIG, record) if item[0] == 'truck')
    assert math.dist((x, y), truck[1][:2]) == pytest.approx((length + truck[2][0]) / 2.0)
    assert yaw == truck[1][2] and width <= truck[2][1]
    assert 'dock leveler' not in [item[0] for item in scenario.furniture(CONFIG, record)]
    world = ET.fromstring(scenario.render_world(record, CONFIG, tmp_path))
    plate = world.find(".//model[@name='dock_leveler']")
    assert plate.find('.//collision') is None
    for visual in plate.iter('visual'):
        height = float(visual.find('.//size').text.split()[2])
        assert float(visual.find('pose').text.split()[2]) + height / 2.0 < 0.005


@pytest.mark.skipif(shutil.which('gz') is None, reason='gz CLI not available')
def test_world_is_valid_sdf(tmp_path):
    world, record = scenario.write(0, tmp_path, name='p2_warehouse', root=PACKAGE, obstacles=2,
                                   marker_dir=PACKAGE / 'models' / 'markers')
    assert len(record.obstacles) == 2 and world.read_text().count('name="obstacle_') >= 2
    result = subprocess.run(['gz', 'sdf', '-k', str(world)], capture_output=True, text=True,
                            timeout=120)
    assert result.returncode == 0, result.stdout + result.stderr
    assert 'Valid' in result.stdout
