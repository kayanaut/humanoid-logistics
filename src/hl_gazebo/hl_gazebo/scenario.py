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
Seeded scenarios: one seed gives one world file and one scenario record.

`sample(seed)` draws the table and shelf heights, the shelf slot, and the box type, pose, mass
and friction from the ranges in config/<name>.yaml, with `random.Random(seed)` only, so the same
seed gives the same scene on every machine. `render_world(scenario)` turns the record into an
SDF world; `write(seed, directory)` stores both next to each other.

Frames: the world origin lies on the floor, z up. Each piece of furniture is described in the
frame of its station: the floor below the pelvis of a robot that works there, x towards the
furniture. In the P1 cell both stations are the world origin, where the robot is pinned.
"""

from dataclasses import asdict, dataclass, field
import math
import pathlib
import random

import yaml

PACKAGE_SOURCE = pathlib.Path(__file__).resolve().parent.parent
# Orientation of the marker panel on each face of the box: the x, y and z axes of the panel in the
# box frame. z is the outward normal of the face, y points up on the four sides.
FACE_AXES = {
    'top': ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
    'x_plus': ((0, 1, 0), (0, 0, 1), (1, 0, 0)),
    'x_minus': ((0, -1, 0), (0, 0, 1), (-1, 0, 0)),
    'y_plus': ((-1, 0, 0), (0, 0, 1), (0, 1, 0)),
    'y_minus': ((1, 0, 0), (0, 0, 1), (0, -1, 0)),
}
PANEL_OFFSET = 0.0005  # m from the face of the box to the middle of the panel
# Brightness of the hall and of the sun (1.0 is full), and where the sunlight goes.
LIGHTING = {'ambient': 0.6, 'sun': 0.85, 'direction': [-0.4, 0.2, -0.9]}


def share_dir():
    """Installed share directory, or the source tree when the package is not installed."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return pathlib.Path(get_package_share_directory('hl_gazebo'))
    except Exception:  # noqa: BLE001 - not installed (unit tests on the source tree)
        return PACKAGE_SOURCE


def load_config(name='p1_cell', root=None):
    """Load a scene and the box catalogue. A scene may extend another one and replace values."""
    root = pathlib.Path(root) if root else share_dir()
    cell = yaml.safe_load((root / 'config' / f'{name}.yaml').read_text())
    if 'extends' in cell:
        changes, (cell, _) = cell, load_config(cell['extends'], root)
        for key, value in changes.items():
            cell[key] = {**cell.get(key, {}), **value} if isinstance(value, dict) else value
        del cell['extends']
    cell['name'] = name
    boxes = yaml.safe_load((root / 'config' / 'boxes.yaml').read_text())
    return cell, boxes


@dataclass
class Box:
    name: str
    kind: str            # catalogue type in config/boxes.yaml
    size: list           # [x, y, z] m
    mass: float          # kg
    mu: float
    pose: list           # [x, y, z, yaw] m, rad; z is the centre
    colour: list
    markers: dict = field(default_factory=dict)   # face -> marker id


@dataclass
class Scenario:
    seed: int
    world_name: str
    table_top: float     # m, height of the table surface
    shelf_top: float     # m, height of the shelf deck surface
    slot: int
    slot_pose: list      # [x, y, z, yaw] m, rad: box centre and yaw when placed
    box: Box
    name: str = 'p1_cell'    # config/<name>.yaml
    # Poses on the floor, [x, y, yaw] m, rad.
    start_pose: list = field(default_factory=lambda: [0.0, 0.0, 0.0])     # of the robot
    pick_station: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    place_station: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    # Things in the hall that are not on the robot's map: {name, pose: [x, y, yaw], size}.
    obstacles: list = field(default_factory=list)
    lighting: dict = field(default_factory=lambda: dict(LIGHTING))

    def to_dict(self):
        return asdict(self)


def _uniform(rng, bounds):
    low, high = bounds
    return rng.uniform(low, high)


def from_station(station, pose):
    """Convert [x, y, z, yaw] from the frame of a station to the world."""
    x, y, z, yaw = pose
    cos, sin = math.cos(station[2]), math.sin(station[2])
    return [round(station[0] + cos * x - sin * y, 4), round(station[1] + sin * x + cos * y, 4),
            z, round(station[2] + yaw, 4)]


def station_poses(cell):
    """Return the start, pick and place poses of the robot, [x, y, yaw] m, rad."""
    stations = cell.get('stations', {})
    return [[float(x), float(y), round(math.radians(yaw), 6)]
            for x, y, yaw in (stations.get(key, (0.0, 0.0, 0.0))
                              for key in ('start', 'pick', 'place'))]


def sample(seed, config=None):
    """Draw one scenario. The order of the draws is part of the contract: do not reorder."""
    cell, boxes = config or load_config()
    rng = random.Random(int(seed))
    table_top = round(_uniform(rng, cell['table']['top_height']), 4)
    shelf_top = round(_uniform(rng, cell['shelf']['top_height']), 4)
    slots = cell['shelf']['slots']
    slot = rng.randrange(len(slots))
    box_cfg = cell['box']
    box_type = rng.choice(box_cfg['types'])
    size = [float(v) for v in boxes['types'][box_type]['size']]
    x = round(_uniform(rng, box_cfg['x']), 4)
    y = round(_uniform(rng, box_cfg['y']), 4)
    yaw = round(math.radians(_uniform(rng, box_cfg['yaw'])), 4)
    mass = round(_uniform(rng, box_cfg['mass']), 3)
    mu = round(_uniform(rng, box_cfg['mu']), 3)
    faces = boxes['markers']['faces']
    markers = {face: index for index, face in enumerate(faces)}  # box index 0
    start, pick, place = station_poses(cell)
    slot_yaw = (yaw if cell['shelf'].get('preserve_box_yaw', False) else
                math.radians(cell['shelf']['slot_yaw']))
    slot_pose = from_station(place, [
        float(slots[slot]['x']), float(slots[slot]['y']), round(shelf_top + size[2] / 2.0, 4),
        round(slot_yaw, 4)])
    box = Box(box_cfg['name'], box_type, size, mass, mu,
              from_station(pick, [x, y, round(table_top + size[2] / 2.0, 4), yaw]),
              [float(c) for c in boxes['types'][box_type]['colour']], markers)
    return Scenario(int(seed), cell['world_name'], table_top, shelf_top, slot, slot_pose, box,
                    cell['name'], start, pick, place)


def furniture(config, record):
    """Return what stands on the floor plan: (name, [x, y, yaw] of the centre, [length, width])."""
    cell, _ = config
    plans = []
    table = cell['table']
    plans.append(('table', record.pick_station, table['front_x'] + table['depth'] / 2.0,
                  (table['y_max'] + table['y_min']) / 2.0,
                  [table['depth'], table['y_max'] - table['y_min']]))
    if cell['shelf'].get('kind') == 'truck':
        truck = cell['shelf']
        plans.append(('truck', record.place_station, truck['front_x'] + truck['depth'] / 2.0, 0.0,
                      [truck['depth'], truck['width'] + 0.06]))    # with both side walls
        # The wheels reach beyond the deck towards the robot. The LiDAR sees them, so the map
        # must show them, or the skills at the truck would take them for an obstacle.
        chassis = record.shelf_top - truck['thickness'] - truck['underride']
        radius = truck['underride'] + chassis / 2.0
        for name, sign in (('truck wheel left', 1), ('truck wheel right', -1)):
            plans.append((name, record.place_station, truck['front_x'] + truck['depth'] - radius,
                          sign * (truck['width'] / 2.0 - 0.07), [2.0 * radius, 0.14]))
    return [_on_floor(*plan) for plan in plans]


def floor_marks(config, record):
    """Return what lies flush in the floor, like furniture(): the robot may walk over it."""
    cell, _ = config
    if 'dock_leveler' not in cell:
        return []
    plate = cell['dock_leveler']
    return [_on_floor('dock leveler', record.place_station,
                      cell['shelf']['front_x'] - plate['length'] / 2.0, 0.0,
                      [plate['length'], plate['width']])]


def _on_floor(name, station, x, y, size):
    wx, wy, _, yaw = from_station(station, [x, y, 0.0, 0.0])
    return name, [wx, wy, yaw], size


def sample_obstacles(seed, count, config, record):
    """
    Draw obstacles that stand in the robot's way between two stations.

    They have their own random generator: a scene with obstacles has the same box, slot and deck
    height as the scene without them.
    """
    cell, _ = config
    ranges = cell['obstacles']
    rng = random.Random(f'obstacles-{int(seed)}')
    corners = [record.start_pose]
    for station in (record.pick_station, record.place_station):
        distance = cell['station_distance']
        corners.append([station[0] - distance * math.cos(station[2]),
                        station[1] - distance * math.sin(station[2]), station[2]])
    legs = [(corners[1], corners[2]), (corners[2], corners[0])]
    obstacles = []
    for index in range(int(count)):
        (ax, ay, _), (bx, by, _) = legs[index % len(legs)]
        along = _uniform(rng, ranges['along'])
        aside = _uniform(rng, ranges['aside'])
        length = math.hypot(bx - ax, by - ay)
        x = ax + along * (bx - ax) - aside * (by - ay) / length
        y = ay + along * (by - ay) + aside * (bx - ax) / length
        obstacles.append({
            'name': f'obstacle_{index}',
            'pose': [round(x, 3), round(y, 3), round(_uniform(rng, [0.0, math.pi]), 3)],
            'size': [round(_uniform(rng, ranges['size'][axis]), 3) for axis in range(3)]})
    return obstacles


def sample_lighting(seed, config):
    """Draw the light of the hall, with its own random generator: the rest stays the same."""
    ranges = config[0]['lighting']
    rng = random.Random(f'lighting-{int(seed)}')
    ambient, sun = (round(_uniform(rng, ranges[key]), 3) for key in ('ambient', 'sun'))
    tilt = math.radians(_uniform(rng, ranges['tilt']))
    heading = _uniform(rng, [-math.pi, math.pi])
    return {'ambient': ambient, 'sun': sun, 'direction': [
        round(math.sin(tilt) * math.cos(heading), 3),
        round(math.sin(tilt) * math.sin(heading), 3), round(-math.cos(tilt), 3)]}


# -- SDF rendering -----------------------------------------------------------------------------
def _f(value):
    return f'{value:.6g}'


def _vec(values):
    return ' '.join(_f(v) for v in values)


def _box_element(name, pose, size, colour, collision=True, static_visual=True):
    material = (f'<material><ambient>{_vec(colour)} 1</ambient>'
                f'<diffuse>{_vec(colour)} 1</diffuse></material>')
    geometry = f'<geometry><box><size>{_vec(size)}</size></box></geometry>'
    parts = [f'<visual name="{name}_visual"><pose>{_vec(pose)}</pose>{geometry}{material}'
             '</visual>']
    if collision:
        parts.append(f'<collision name="{name}_collision"><pose>{_vec(pose)}</pose>{geometry}'
                     '</collision>')
    return ''.join(parts)


def _model_pose(station, x, y):
    wx, wy, _, yaw = from_station(station, [x, y, 0.0, 0.0])
    return _vec([wx, wy, 0, 0, 0, yaw])


def _table(cell, top, station):
    table = cell['table']
    depth, thickness = table['depth'], table['thickness']
    width = table['y_max'] - table['y_min']
    cx = table['front_x'] + depth / 2.0
    cy = (table['y_max'] + table['y_min']) / 2.0
    colour = table['colour']
    parts = [_box_element('top', [0, 0, top - thickness / 2.0, 0, 0, 0],
                          [depth, width, thickness], colour)]
    leg = 0.04
    for i, (sx, sy) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1))):
        px = sx * (depth / 2.0 - table['leg_inset'] - leg / 2.0)
        py = sy * (width / 2.0 - table['leg_inset'] - leg / 2.0)
        height = top - thickness
        parts.append(_box_element(f'leg{i}', [px, py, height / 2.0, 0, 0, 0],
                                  [leg, leg, height], colour))
    return (f'<model name="table"><static>true</static><pose>{_model_pose(station, cx, cy)}'
            f'</pose><link name="link">{"".join(parts)}</link></model>')


def _truck(cell, top, station):
    """Rear of a truck: a cargo deck with walls, open towards the robot, on two wheels."""
    truck = cell['shelf']
    depth, width, wall = truck['depth'], truck['width'], truck['wall_height']
    thickness, panel = truck['thickness'], 0.03
    colour, body = truck['colour'], truck['body_colour']
    middle = top + (wall - thickness) / 2.0
    chassis = top - thickness - truck['underride']
    radius = truck['underride'] + chassis / 2.0
    parts = [
        _box_element('deck', [0, 0, top - thickness / 2.0, 0, 0, 0], [depth, width, thickness],
                     colour),
        _box_element('back_wall', [(depth + panel) / 2.0, 0, middle, 0, 0, 0],
                     [panel, width + 2 * panel, wall + thickness], body),
        # The chassis is set back, so that the feet fit below the deck.
        _box_element('chassis', [truck['setback'] / 2.0, 0,
                                 truck['underride'] + chassis / 2.0, 0, 0, 0],
                     [depth - truck['setback'], width - 0.3, chassis], body),
    ]
    for side, sign in (('left', 1), ('right', -1)):
        parts.append(_box_element(
            f'wall_{side}', [0, sign * (width + panel) / 2.0, middle, 0, 0, 0],
            [depth, panel, wall + thickness], body))
        wheel = [depth / 2.0 - radius, sign * (width / 2.0 - 0.07), radius, math.pi / 2.0, 0, 0]
        parts.append(
            f'<visual name="wheel_{side}"><pose>{_vec(wheel)}</pose><geometry><cylinder>'
            f'<radius>{_f(radius)}</radius><length>0.14</length></cylinder></geometry><material>'
            '<ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material></visual>')
    pose = _model_pose(station, truck['front_x'] + depth / 2.0, 0.0)
    return (f'<model name="truck_shelf"><static>true</static><pose>{pose}</pose>'
            f'<link name="link">{"".join(parts)}</link></model>')


def _dock_leveler(config, record):
    """Return the plate in front of the truck: visible, but without a collision."""
    plate, parts = config[0]['dock_leveler'], []
    _, pose, (length, width) = floor_marks(config, record)[0]
    stripe = plate['stripe']
    for name, y, across, top, colour in (
            ('plate', 0.0, width, 0.002, plate['colour']),
            ('stripe_left', (width - stripe) / 2.0, stripe, 0.003, plate['stripe_colour']),
            ('stripe_right', (stripe - width) / 2.0, stripe, 0.003, plate['stripe_colour'])):
        parts.append(_box_element(name, [0, y, top / 2.0, 0, 0, 0], [length, across, top],
                                  colour, collision=False))
    return (f'<model name="dock_leveler"><static>true</static><pose>{_vec(pose[:2])} 0 0 0 '
            f'{_f(pose[2])}</pose><link name="link">{"".join(parts)}</link></model>')


def _shelf(cell, top, station):
    shelf = cell['shelf']
    if shelf.get('kind') == 'truck':
        return _truck(cell, top, station)
    length = shelf['x_max'] - shelf['x_min']
    depth, thickness, wall = shelf['depth'], shelf['thickness'], shelf['wall_height']
    cx = (shelf['x_max'] + shelf['x_min']) / 2.0
    cy = shelf['near_y'] - depth / 2.0
    colour = shelf['colour']
    panel = 0.02
    parts = [
        _box_element('deck', [0, 0, top - thickness / 2.0, 0, 0, 0],
                     [length, depth, thickness], colour),
        # Base below the deck, set back from the near edge so the hips stay clear.
        _box_element('base', [0, -0.05, (top - thickness) / 2.0, 0, 0, 0],
                     [length, depth - 0.10, top - thickness], colour),
        _box_element('back_wall', [0, -depth / 2.0 + panel / 2.0, top + wall / 2.0, 0, 0, 0],
                     [length, panel, wall], colour),
        # One side wall only, at the far end: the side towards the table stays open for the
        # coordinated two-hand grasp while the box moves onto the shelf.
        _box_element('wall_far_x', [length / 2.0 - panel / 2.0, 0, top + wall / 2.0, 0, 0, 0],
                     [panel, depth, wall], colour),
    ]
    return (f'<model name="truck_shelf"><static>true</static><pose>{_model_pose(station, cx, cy)}'
            f'</pose><link name="link">{"".join(parts)}</link></model>')


def marker_texture(boxes, marker_id, marker_dir):
    markers = boxes['markers']
    return pathlib.Path(marker_dir) / f"{markers['dictionary'].lower()}_{marker_id:03d}.png"


def marker_side(boxes):
    """Side of a marker texture [m]: the black square plus a one-cell quiet zone."""
    markers = boxes['markers']
    return markers['size'] * (markers['cells'] + 2) / markers['cells']


def obstacle_model(obstacle):
    """Return the SDF model of a box that stands on the floor."""
    x, y, yaw = obstacle['pose']
    size = obstacle['size']
    return (f'<model name="{obstacle["name"]}"><static>true</static>'
            f'<pose>{_vec([x, y, size[2] / 2.0, 0, 0, yaw])}</pose><link name="link">'
            f'{_box_element("body", [0, 0, 0, 0, 0, 0], size, [0.75, 0.35, 0.15])}</link></model>')


def _box(scenario, boxes, marker_dir):
    box = scenario.box
    sx, sy, sz = box.size
    m = box.mass
    inertia = (m / 12.0 * (sy ** 2 + sz ** 2), m / 12.0 * (sx ** 2 + sz ** 2),
               m / 12.0 * (sx ** 2 + sy ** 2))
    geometry = f'<geometry><box><size>{_vec(box.size)}</size></box></geometry>'
    surface = (f'<surface><friction><ode><mu>{_f(box.mu)}</mu><mu2>{_f(box.mu)}</mu2></ode>'
               '</friction></surface>')
    colour = box.colour
    parts = [
        f'<inertial><mass>{_f(m)}</mass><inertia><ixx>{_f(inertia[0])}</ixx><ixy>0</ixy>'
        f'<ixz>0</ixz><iyy>{_f(inertia[1])}</iyy><iyz>0</iyz><izz>{_f(inertia[2])}</izz>'
        '</inertia></inertial>',
        f'<collision name="collision">{geometry}{surface}</collision>',
        f'<visual name="visual">{geometry}<material><ambient>{_vec(colour)} 1</ambient>'
        f'<diffuse>{_vec(colour)} 1</diffuse></material></visual>',
    ]
    side = marker_side(boxes)
    half = (sx / 2.0, sy / 2.0, sz / 2.0)
    for face, marker_id in box.markers.items():
        x_axis, y_axis, normal = FACE_AXES[face]
        offset = [normal[i] * (half[i] + PANEL_OFFSET) for i in range(3)]
        # No face looks straight down, so the pitch never reaches 90 degrees.
        roll = math.atan2(y_axis[2], normal[2])
        pitch = math.asin(-x_axis[2])
        yaw = math.atan2(x_axis[1], x_axis[0])
        size = [side, side, 0.001]
        texture = marker_texture(boxes, marker_id, marker_dir)
        parts.append(
            f'<visual name="marker_{face}"><pose>{_vec(offset)} {_vec([roll, pitch, yaw])}</pose>'
            f'<geometry><box><size>{_vec(size)}</size></box></geometry>'
            '<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>'
            f'<pbr><metal><albedo_map>{texture}</albedo_map><metalness>0</metalness>'
            '<roughness>1</roughness></metal></pbr></material></visual>')
    x, y, z, yaw = box.pose
    # Ground truth for the sim_ground_truth object source: the model pose in the world frame on
    # /model/<name>/pose, with child_frame_id = <name> (bridged to /hl/sim/ground_truth/poses).
    pose_publisher = (
        '<plugin filename="gz-sim-pose-publisher-system" '
        'name="gz::sim::systems::PosePublisher"><publish_link_pose>false</publish_link_pose>'
        '<publish_model_pose>true</publish_model_pose><publish_collision_pose>false'
        '</publish_collision_pose><publish_visual_pose>false</publish_visual_pose>'
        '<publish_nested_model_pose>false</publish_nested_model_pose>'
        '<use_pose_vector_msg>true</use_pose_vector_msg>'
        '<update_frequency>50</update_frequency></plugin>')
    return (f'<model name="{box.name}"><pose>{_vec([x, y, z, 0, 0, yaw])}</pose>'
            f'<link name="link">{"".join(parts)}</link>{pose_publisher}</model>')


WORLD_HEAD = """<?xml version="1.0"?>
<!-- Generated by hl_gazebo/scenario.py from config/{name}.yaml, seed {seed}. Do not edit. -->
<sdf version="1.11">
  <world name="{world_name}">
    <physics name="dart_1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.81</gravity>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <scene>
      <ambient>{ambient} 1</ambient>
      <background>0.75 0.8 0.85 1</background>
      <shadows>false</shadows>
      <grid>false</grid>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>{sun} 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>{direction}</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
          <material><ambient>0.45 0.45 0.45 1</ambient><diffuse>0.55 0.55 0.55 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""


def _media_camera(cell):
    """Return a static third-person camera for videos and GIFs, outside the robot's reach."""
    camera = cell['media_camera']
    return (f'<model name="media_camera"><static>true</static><pose>{_vec(camera["pose"])}</pose>'
            '<link name="link"><sensor name="media_camera" type="camera">'
            f'<always_on>true</always_on><update_rate>{_f(camera["rate"])}</update_rate>'
            f'<topic>{camera["topic"]}</topic><camera><horizontal_fov>{_f(camera["hfov"])}'
            f'</horizontal_fov><image><width>{camera["width"]}</width>'
            f'<height>{camera["height"]}</height><format>R8G8B8</format></image>'
            '<clip><near>0.05</near><far>20</far></clip></camera></sensor></link></model>')


def render_world(scenario, config=None, marker_dir=None, media_camera=False):
    cell, boxes = config or load_config()
    marker_dir = marker_dir or (share_dir() / 'models' / 'markers')
    light = scenario.lighting
    body = [
        WORLD_HEAD.format(name=scenario.name, seed=scenario.seed, world_name=scenario.world_name,
                          ambient=_vec([light['ambient']] * 3), sun=_vec([light['sun']] * 3),
                          direction=_vec(light['direction'])),
        '    ' + _table(cell, scenario.table_top, scenario.pick_station) + '\n',
        '    ' + _shelf(cell, scenario.shelf_top, scenario.place_station) + '\n',
        '    ' + _box(scenario, boxes, marker_dir) + '\n',
        *('    ' + obstacle_model(obstacle) + '\n' for obstacle in scenario.obstacles),
    ]
    if 'dock_leveler' in cell:
        body.append('    ' + _dock_leveler((cell, boxes), scenario) + '\n')
    if media_camera:
        body.append('    ' + _media_camera(cell) + '\n')
    body.append('  </world>\n</sdf>\n')
    return ''.join(body)


def write(seed, directory, name='p1_cell', root=None, marker_dir=None, media_camera=False,
          obstacles=0, lighting='fixed'):
    """Write <directory>/<name>_<seed>.sdf and scenario.yaml; return (world path, scenario)."""
    config = load_config(name, root)
    scenario = sample(seed, config)
    if obstacles:
        scenario.obstacles = sample_obstacles(seed, obstacles, config, scenario)
    if lighting == 'varied':
        scenario.lighting = sample_lighting(seed, config)
    directory = pathlib.Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    world = directory / f'{name}_{int(seed)}.sdf'
    world.write_text(render_world(scenario, config, marker_dir, media_camera))
    (directory / 'scenario.yaml').write_text(yaml.safe_dump(scenario.to_dict(), sort_keys=False))
    return world, scenario


def from_dict(data):
    """Return the Scenario of a record, as published on /hl/sim/scenario."""
    return Scenario(**{**data, 'box': Box(**data['box'])})


def load_scenario(path):
    """Read a scenario.yaml written by write()."""
    return from_dict(yaml.safe_load(pathlib.Path(path).read_text()))
