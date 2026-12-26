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
"""The floor map, the space the robot fills, and limits that several files must agree on."""

import math
import pathlib
import sys

from ament_index_python.packages import get_package_share_directory
from hl_gazebo import scenario
from hl_manipulation import robot_model
import numpy as np
import pinocchio
import pytest
import yaml

PACKAGE = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PACKAGE))

from hl_navigation import floor_map, robot_body  # noqa: E402, I100

NAV2 = yaml.safe_load((PACKAGE / 'config' / 'nav2.yaml').read_text())
WAREHOUSE = scenario.load_config('p2_warehouse')
P3_GOAL_TOLERANCE = yaml.safe_load((PACKAGE / 'config' / 'nav2_p3.yaml').read_text())[
    'controller_server']['ros__parameters']['goal']['xy_goal_tolerance']


def parameters(node):
    return NAV2[node]['ros__parameters']


def costmap(name):
    return NAV2[name][name]['ros__parameters']


def inside(point, corners):
    """Return whether a point lies in a convex polygon."""
    signs = [(x2 - x1) * (point[1] - y1) - (y2 - y1) * (point[0] - x1)
             for (x1, y1), (x2, y2) in zip(corners, corners[1:] + corners[:1])]
    return min(signs) >= 0.0 or max(signs) <= 0.0


# -- floor map -------------------------------------------------------------------------------
def test_the_map_shows_the_furniture_where_it_stands(tmp_path):
    record = scenario.sample(0, WAREHOUSE)
    furniture = scenario.furniture(WAREHOUSE, record)
    bounds = WAREHOUSE[0]['floor']
    marks = scenario.floor_marks(WAREHOUSE, record)
    path = floor_map.write(tmp_path, bounds, furniture, marks)
    info = yaml.safe_load(path.read_text())
    header, size, _, pixels = (tmp_path / info['image']).read_bytes().split(b'\n', 3)
    width, height = map(int, size.split())
    image = np.frombuffer(pixels, np.uint8).reshape(height, width)
    assert header == b'P5' and info['origin'][:2] == bounds[:2]
    assert width * info['resolution'] == pytest.approx(bounds[2] - bounds[0], abs=0.05)

    def grey(x, y):
        column = int((x - info['origin'][0]) / info['resolution'])
        row = height - 1 - int((y - info['origin'][1]) / info['resolution'])
        return image[row, column]

    def occupied(x, y):
        return grey(x, y) == floor_map.OCCUPIED

    for name, (x, y, yaw), (length, across) in furniture:
        # The wheels of the truck overlap the truck, so only their inside tells them apart.
        outside = () if name.startswith('truck wheel') else (
            (0.5 + 0.1 / length, 0.0, False), (0.0, 0.5 + 0.1 / across, False))
        for ahead, aside, expected in (
                (0.0, 0.0, True), (0.49, 0.49, True), (-0.49, -0.49, True), *outside):
            dx, dy = ahead * length, aside * across
            assert occupied(x + math.cos(yaw) * dx - math.sin(yaw) * dy,
                            y + math.sin(yaw) * dx + math.cos(yaw) * dy) is np.bool_(expected)
    for x, y, _ in (record.start_pose, record.pick_station, record.place_station):
        assert not occupied(x, y)
    # The dock leveler shows on the map, and Nav2 reads it as free floor.
    assert grey(*marks[0][1][:2]) == floor_map.MARK
    assert (255 - floor_map.MARK) / 255 < info['free_thresh']


def test_a_hollow_map_keeps_the_outline_and_hides_the_inside():
    record = scenario.sample(0, WAREHOUSE)
    furniture, bounds = scenario.furniture(WAREHOUSE, record), WAREHOUSE[0]['floor']
    solid = floor_map.draw(bounds, furniture)
    hollow = floor_map.draw(bounds, furniture, hollow=True)
    changed = solid != hollow
    assert (solid[changed] == floor_map.OCCUPIED).all()
    assert (hollow[changed] == floor_map.UNKNOWN).all()
    # No free cell touches an unknown one, so the outline is closed.
    free = np.pad(hollow == floor_map.FREE, 1)
    beside_free = free[:-2, 1:-1] | free[2:, 1:-1] | free[1:-1, :-2] | free[1:-1, 2:]
    assert not (beside_free & (hollow == floor_map.UNKNOWN)).any()
    assert 0.25 < (255 - floor_map.UNKNOWN) / 255 < 0.65   # thresholds of floor_map.write


# -- the robot at its waypoints ----------------------------------------------------------------
def farthest_view(box_z, pelvis_z):
    """Return how far ahead of the pelvis the camera still sees the whole marker on a box front."""
    body = robot_model.robot_collision()
    pinocchio.framesForwardKinematics(
        body.model, body.data, body.configuration(robot_model.posture('home')))
    pelvis, camera = (body.data.oMf[body.model.getFrameId(name)]
                      for name in ('pelvis', 'd435_link'))
    camera = pelvis.inverse() * camera
    vertical = math.tan(1.2043 / 2) * 480 / 640           # g1_sensors.gazebo.xacro
    top = np.array([0.0, 0.0, box_z + 0.05 - pelvis_z])   # of a marker 0.10 m high
    seen = 0.0
    for ahead in np.arange(0.4, 1.2, 0.01):
        top[0] = ahead - 0.10                             # the front of a box 0.20 m deep
        x, _, z = camera.rotation.T @ (top - camera.translation)
        if x > 0.0 and z < vertical * x:
            seen = ahead
    return seen


def test_the_walking_robot_sees_the_box_from_its_waypoints():
    """Camera runs on seeds 12 to 23 lost the box, because the robot stood too far away."""
    cell, boxes = scenario.load_config('p4_warehouse')
    pelvis_z = 0.72                                       # m, 1 cm below the standing robot
    height = max(kind['size'][2] for kind in boxes['types'].values())
    farthest = max(cell['box']['x']) + cell['viewing_distance'] + P3_GOAL_TOLERANCE
    assert farthest < farthest_view(max(cell['table']['top_height']) + height / 2, pelvis_z)
    slot = max(slot['x'] for slot in cell['shelf']['slots']) + 0.04     # parked 4 cm short
    assert slot + cell['checking_distance'] < farthest_view(
        max(cell['shelf']['top_height']) + height / 2, pelvis_z)


# -- the robot in the LiDAR cloud ------------------------------------------------------------
@pytest.mark.parametrize('point, home, holding, reaching', [
    ((0.22, 0.35, 1.06), False, False, False),    # a hand at home
    ((0.42, 0.10, 1.00), True, False, False),     # the held box, or something in the way
    ((0.22, -0.60, 1.30), True, True, False),     # an arm that just let go of a box
    ((0.45, 0.10, 0.50), True, True, True),       # a low obstacle in front of the robot
    ((1.20, 0.00, 0.00), True, True, True),       # the floor
    ((9.00, 0.00, 0.00), True, True, True),       # far away: the way to it is free
    ((0.10, 0.00, 0.50), False, False, False),    # the legs
])
def test_only_the_robot_and_its_box_leave_the_cloud(point, home, holding, reaching):
    points = np.array([point])
    for arms, expected in (('home', home), ('holding', holding), ('reaching', reaching)):
        assert robot_body.shows_the_hall(points, arms)[0] == expected, arms


def test_the_footprint_covers_the_robot_at_home():
    body = robot_model.robot_collision()
    body.distances(robot_model.posture('home'), [])
    for item, placement in zip(body.geometry.geometryObjects, body.geometry_data.oMg):
        item.geometry.computeLocalAABB()
        low, high = item.geometry.aabb_local.min_, item.geometry.aabb_local.max_
        for corner in np.stack(np.meshgrid(*zip(low, high)), -1).reshape(-1, 3):
            point = placement.act(corner)
            assert inside(point[:2], robot_body.FOOTPRINT['home']), (item.name, point)


def test_the_footprint_covers_every_box_in_the_hands():
    """The approach parks 0.30 m from the box, centred on it."""
    cell, boxes = WAREHOUSE
    for name in cell['box']['types']:
        length, width, _ = boxes['types'][name]['size']
        for x in cell['box']['x']:
            for yaw in map(math.radians, cell['box']['yaw']):
                for ahead, aside in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
                    dx, dy = ahead * length / 2.0, aside * width / 2.0
                    corner = (x + math.cos(yaw) * dx - math.sin(yaw) * dy,
                              math.sin(yaw) * dx + math.cos(yaw) * dy)
                    assert inside(corner, robot_body.FOOTPRINT['holding']), (name, corner)


def test_the_walking_footprint_covers_every_box_that_the_robot_has_tucked_in():
    """The walking pick pulls the box back to 0.24 m ahead of the pelvis."""
    cell, boxes = WAREHOUSE
    corners = robot_body.footprint('holding', walking=True)
    for name in cell['box']['types']:
        length, width, _ = boxes['types'][name]['size']
        for yaw in map(math.radians, cell['box']['yaw']):
            for ahead, aside in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
                dx, dy = ahead * length / 2.0, aside * width / 2.0
                corner = (0.24 + math.cos(yaw) * dx - math.sin(yaw) * dy,
                          math.sin(yaw) * dx + math.cos(yaw) * dy)
                assert inside(corner, corners), (name, corner)


def test_only_a_held_box_changes_the_footprint_of_a_walking_robot():
    for arms in ('home', 'holding', 'reaching'):
        assert robot_body.footprint(arms) == robot_body.FOOTPRINT.get(arms)
    assert robot_body.footprint('home', walking=True) == robot_body.FOOTPRINT['home']


# -- configuration ---------------------------------------------------------------------------
def test_both_costmaps_see_the_same_hall():
    local, world = costmap('local_costmap'), costmap('global_costmap')
    assert local['plugins'] == world['plugins']
    for layer in local['plugins']:
        assert local[layer] == world[layer], layer


def test_every_return_clears_the_way_to_it():
    """A wall that has gone leaves marks; the rays that clear them end far behind it."""
    layer = costmap('global_costmap')['voxel_layer']
    assert layer['observation_sources'].split() == ['obstacles', 'rays']
    assert layer['rays']['clearing'] and not layer['rays']['marking']
    assert layer['rays']['raytrace_max_range'] > layer['obstacles']['obstacle_max_range']
    assert layer['rays']['max_obstacle_height'] > layer['max_obstacle_height']


def test_nav2_starts_with_the_footprint_of_empty_hands():
    corners = yaml.safe_load(costmap('local_costmap')['footprint'])
    assert [tuple(corner) for corner in corners] == list(robot_body.FOOTPRINT['home'])
    half_width = max(y for corners in robot_body.FOOTPRINT.values() for _, y in corners)
    assert costmap('global_costmap')['robot_radius'] >= half_width


def test_nav2_stays_below_the_limits_of_the_base():
    """A plan that the base cannot follow would make the robot leave its path."""
    share = pathlib.Path(get_package_share_directory('hl_control'))
    base = yaml.safe_load((share / 'config' / 'controllers_planar.yaml').read_text())[
        'planar_base_controller']['ros__parameters']
    mppi = parameters('controller_server')['FollowPath']
    speeds = (max(mppi['vx_max'], -mppi['vx_min']), mppi['vy_max'], mppi['wz_max'])
    for speed, limit in zip(speeds, base['max_velocity']):
        assert speed <= limit
    for name, limit in zip(('ax_max', 'ay_max', 'az_max'), base['max_acceleration']):
        assert mppi[name] <= limit


def test_every_velocity_is_stamped():
    """Jazzy still publishes a plain Twist by default; the gate and the base expect a stamp."""
    for node in ('controller_server', 'collision_monitor'):
        assert parameters(node)['enable_stamped_cmd_vel'] is True
