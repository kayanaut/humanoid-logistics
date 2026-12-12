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
Seeded scenarios of the P1 cell: one seed gives one world file and one scenario record.

`sample(seed)` draws the table and shelf heights, the shelf slot, and the box type, pose, mass
and friction from the ranges in config/p1_cell.yaml, with `random.Random(seed)` only, so the same
seed gives the same scene on every machine. `render_world(scenario)` turns the record into an
SDF world; `write(seed, directory)` stores both next to each other.

Frames: the world origin lies on the floor below the pinned pelvis, x forward, z up.
"""

from dataclasses import asdict, dataclass, field
import math
import pathlib
import random

import yaml

PACKAGE_SOURCE = pathlib.Path(__file__).resolve().parent.parent
FACE_NORMALS = {
    'top': (0.0, 0.0, 1.0), 'x_plus': (1.0, 0.0, 0.0), 'x_minus': (-1.0, 0.0, 0.0),
    'y_plus': (0.0, 1.0, 0.0), 'y_minus': (0.0, -1.0, 0.0),
}


def share_dir():
    """Installed share directory, or the source tree when the package is not installed."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return pathlib.Path(get_package_share_directory('hl_gazebo'))
    except Exception:  # noqa: BLE001 - not installed (unit tests on the source tree)
        return PACKAGE_SOURCE


def load_config(name='p1_cell', root=None):
    root = pathlib.Path(root) if root else share_dir()
    cell = yaml.safe_load((root / 'config' / f'{name}.yaml').read_text())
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

    def to_dict(self):
        return asdict(self)


def _uniform(rng, bounds):
    low, high = bounds
    return rng.uniform(low, high)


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
    slot_yaw = (yaw if cell['shelf'].get('preserve_box_yaw', False) else
                math.radians(cell['shelf']['slot_yaw']))
    slot_pose = [float(slots[slot]['x']), float(slots[slot]['y']),
                 round(shelf_top + size[2] / 2.0, 4), round(slot_yaw, 4)]
    box = Box(box_cfg['name'], box_type, size, mass, mu,
              [x, y, round(table_top + size[2] / 2.0, 4), yaw],
              [float(c) for c in boxes['types'][box_type]['colour']], markers)
    return Scenario(int(seed), cell['world_name'], table_top, shelf_top, slot, slot_pose, box)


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


def _table(cell, top):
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
    return (f'<model name="table"><static>true</static><pose>{_vec([cx, cy, 0, 0, 0, 0])}'
            f'</pose><link name="link">{"".join(parts)}</link></model>')


def _shelf(cell, top):
    shelf = cell['shelf']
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
    return (f'<model name="truck_shelf"><static>true</static><pose>{_vec([cx, cy, 0, 0, 0, 0])}'
            f'</pose><link name="link">{"".join(parts)}</link></model>')


def marker_texture(boxes, marker_id, marker_dir):
    markers = boxes['markers']
    return pathlib.Path(marker_dir) / f"{markers['dictionary'].lower()}_{marker_id:03d}.png"


def marker_side(boxes):
    """Side of a marker texture [m]: the black square plus a one-cell quiet zone."""
    markers = boxes['markers']
    return markers['size'] * (markers['cells'] + 2) / markers['cells']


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
        normal = FACE_NORMALS[face]
        offset = [normal[i] * (half[i] + 0.0005) for i in range(3)]
        # Keep each texture on a thin local-xy panel and rotate its +z normal out through the
        # corresponding box face. This gives cv::aruco a consistent marker frame on every face.
        marker_rotations = {
            'top': ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
            'x_plus': ((0, 1, 0), (0, 0, 1), (1, 0, 0)),
            'x_minus': ((0, -1, 0), (0, 0, 1), (-1, 0, 0)),
            'y_plus': ((1, 0, 0), (0, 0, -1), (0, 1, 0)),
            'y_minus': ((1, 0, 0), (0, 0, 1), (0, -1, 0)),
        }
        r = marker_rotations[face]
        pitch = math.asin(max(-1.0, min(1.0, -r[2][0])))
        if abs(math.cos(pitch)) > 1e-8:
            roll = math.atan2(r[2][1], r[2][2])
            yaw = math.atan2(r[1][0], r[0][0])
        else:
            roll = 0.0
            yaw = math.atan2(-r[0][1], r[1][1])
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
<!-- Generated by hl_gazebo/scenario.py from config/p1_cell.yaml, seed {seed}. Do not edit. -->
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
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.75 0.8 0.85 1</background>
      <shadows>false</shadows>
      <grid>false</grid>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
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
    body = [
        WORLD_HEAD.format(seed=scenario.seed, world_name=scenario.world_name),
        '    ' + _table(cell, scenario.table_top) + '\n',
        '    ' + _shelf(cell, scenario.shelf_top) + '\n',
        '    ' + _box(scenario, boxes, marker_dir) + '\n',
    ]
    if media_camera:
        body.append('    ' + _media_camera(cell) + '\n')
    body.append('  </world>\n</sdf>\n')
    return ''.join(body)


def write(seed, directory, name='p1_cell', root=None, marker_dir=None, media_camera=False):
    """Write <directory>/<name>_<seed>.sdf and scenario.yaml; return (world path, scenario)."""
    config = load_config(name, root)
    scenario = sample(seed, config)
    directory = pathlib.Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    world = directory / f'{name}_{int(seed)}.sdf'
    world.write_text(render_world(scenario, config, marker_dir, media_camera))
    (directory / 'scenario.yaml').write_text(yaml.safe_dump(scenario.to_dict(), sort_keys=False))
    return world, scenario


def load_scenario(path):
    """Read a scenario.yaml written by write()."""
    data = yaml.safe_load(pathlib.Path(path).read_text())
    data['box'] = Box(**data['box'])
    return Scenario(**data)
