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
"""The seeded P1 scenarios: determinism, ranges, geometry and the world files they produce."""

import math
import pathlib
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest

PACKAGE = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PACKAGE))
sys.path.insert(0, str(PACKAGE / 'scripts'))

from hl_gazebo import scenario  # noqa: E402, I100
import make_markers  # noqa: E402, I100

CONFIG = scenario.load_config('p1_cell', PACKAGE)
CELL, BOXES = CONFIG
SEEDS = range(1000)
TORSO_FRONT_X = 0.08  # m, front of the torso collision box above 0.82 m (stand posture)
HIP_EXTENT = (0.14, 0.18, 0.727)  # m: max x, max |y| and top of the hip links (stand posture)


@pytest.fixture(scope='module')
def samples():
    return [scenario.sample(seed, CONFIG) for seed in SEEDS]


def within(value, bounds, tol=1e-9):
    return bounds[0] - tol <= value <= bounds[1] + tol


def test_same_seed_same_scene(tmp_path):
    first = scenario.render_world(scenario.sample(42, CONFIG), CONFIG, tmp_path)
    second = scenario.render_world(scenario.sample(42, CONFIG), CONFIG, tmp_path)
    assert first == second
    assert scenario.sample(42, CONFIG) == scenario.sample(42, CONFIG)
    assert scenario.sample(42, CONFIG) != scenario.sample(43, CONFIG)


def test_write_and_reload(tmp_path):
    world, record = scenario.write(5, tmp_path, root=PACKAGE, marker_dir=tmp_path)
    assert world.exists()
    assert scenario.load_scenario(tmp_path / 'scenario.yaml') == record


def test_ranges_hold_over_many_seeds(samples):
    box_cfg = CELL['box']
    assert CELL['shelf']['top_height'] == [0.75, 0.75]
    assert 0.75 <= min(CELL['shelf']['top_height'])
    assert max(CELL['shelf']['top_height']) <= 0.85
    for record in samples:
        box = record.box
        assert within(record.table_top, CELL['table']['top_height'])
        assert within(record.shelf_top, CELL['shelf']['top_height'])
        assert 0 <= record.slot < len(CELL['shelf']['slots'])
        assert box.kind in box_cfg['types']
        assert within(box.pose[0], box_cfg['x'])
        assert within(box.pose[1], box_cfg['y'])
        assert within(math.degrees(box.pose[3]), box_cfg['yaw'], 1e-2)
        assert within(box.mass, box_cfg['mass'])
        assert within(box.mu, box_cfg['mu'])
        assert box.pose[2] == pytest.approx(record.table_top + box.size[2] / 2.0, abs=1e-3)
    # The draws cover their ranges rather than sticking to one value.
    assert len({r.box.kind for r in samples}) == len(box_cfg['types'])
    assert len({r.slot for r in samples}) == len(CELL['shelf']['slots'])


def footprint_extent(size, yaw):
    """Half extents along x and y of a box footprint turned by yaw."""
    c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
    return (size[0] / 2 * c + size[1] / 2 * s, size[0] / 2 * s + size[1] / 2 * c)


def test_box_rests_on_the_table_and_clears_the_robot(samples):
    table = CELL['table']
    for record in samples:
        x, y, z, yaw = record.box.pose
        ex, ey = footprint_extent(record.box.size, yaw)
        assert table['front_x'] < x < table['front_x'] + table['depth']   # centre over table
        assert table['y_min'] < y - ey and y + ey < table['y_max']
        assert x - ex > TORSO_FRONT_X + 0.02, record.seed                 # 2 cm from the torso


def test_table_and_shelf_clear_the_hips_and_each_other():
    table, shelf = CELL['table'], CELL['shelf']
    lowest_underside = min(table['top_height']) - table['thickness']
    assert table['front_x'] > HIP_EXTENT[0] or lowest_underside > HIP_EXTENT[2]
    shelf_underside = min(shelf['top_height']) - shelf['thickness']
    assert shelf['x_min'] > HIP_EXTENT[0] or shelf_underside > HIP_EXTENT[2]
    # The adjacent support surfaces meet at one edge without overlapping.
    assert shelf['x_min'] == pytest.approx(table['front_x'] + table['depth'])


def test_slots_lie_on_the_shelf_deck(samples):
    shelf = CELL['shelf']
    for record in samples:
        cx, cy, cz, yaw = record.slot_pose
        ex, ey = footprint_extent(record.box.size, yaw)
        assert shelf['x_min'] < cx < shelf['x_max']
        assert shelf['near_y'] - shelf['depth'] < cy < shelf['near_y']
        # The box is supported mostly by the shelf; its rear edge can overhang the flush table
        # seam by a few centimetres while its centre of mass remains inside the shelf footprint.
        overlap_x = max(0.0, min(cx + ex, shelf['x_max']) - max(cx - ex, shelf['x_min']))
        overlap_y = max(0.0, min(cy + ey, shelf['near_y']) -
                        max(cy - ey, shelf['near_y'] - shelf['depth']))
        assert overlap_x * overlap_y / (4.0 * ex * ey) >= 0.65
        assert cz == pytest.approx(record.shelf_top + record.box.size[2] / 2.0, abs=1e-3)


def test_world_contents(tmp_path):
    record = scenario.sample(3, CONFIG)
    root = ET.fromstring(scenario.render_world(record, CONFIG, tmp_path))
    world = root.find('world')
    physics = world.find('physics')
    assert physics.get('type') == 'dart'
    assert float(physics.find('max_step_size').text) == pytest.approx(0.001)
    models = {m.get('name'): m for m in world.findall('model')}
    assert {'ground_plane', 'table', 'truck_shelf', 'box'} <= set(models)
    box = models['box']
    assert float(box.find('link/inertial/mass').text) == pytest.approx(record.box.mass)
    mu = box.find('link/collision/surface/friction/ode/mu')
    assert float(mu.text) == pytest.approx(record.box.mu)
    textures = [v.find('material/pbr/metal/albedo_map').text
                for v in box.findall('link/visual') if v.get('name').startswith('marker_')]
    assert len(textures) == len(BOXES['markers']['faces'])


def rotation(roll, pitch, yaw):
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def test_markers_lie_flat_on_their_faces(tmp_path):
    """Until 2026-12-16 the panels of the four side faces stood edge-on, so no camera read them."""
    record = scenario.sample(0, CONFIG)
    root = ET.fromstring(scenario.render_world(record, CONFIG, tmp_path))
    box = next(m for m in root.iter('model') if m.get('name') == 'box')
    for face, axes in scenario.FACE_AXES.items():
        visual = box.find(f"link/visual[@name='marker_{face}']")
        pose = [float(v) for v in visual.find('pose').text.split()]
        matrix = rotation(*pose[3:])
        for column, axis in enumerate(axes):
            assert [row[column] for row in matrix] == pytest.approx(axis, abs=1e-4), face
        normal = axes[2]
        for i in range(3):
            assert pose[i] == pytest.approx(normal[i] * (record.box.size[i] / 2.0 + 0.0005))


def test_marker_ids_are_unique_and_textures_current(tmp_path):
    record = scenario.sample(0, CONFIG)
    ids = list(record.box.markers.values())
    assert len(ids) == len(set(ids)) == len(BOXES['markers']['faces'])
    assert max(ids) < BOXES['markers']['count']
    generated = make_markers.generate(tmp_path)
    committed = PACKAGE / 'models' / 'markers'
    for path in generated:
        assert (committed / path.name).read_bytes() == path.read_bytes(), path.name
    assert len(list(committed.glob('*.png'))) == len(generated)


@pytest.mark.skipif(shutil.which('gz') is None, reason='gz CLI not available')
@pytest.mark.parametrize('seed', [0, 1, 2])
def test_world_is_valid_sdf(tmp_path, seed):
    world, _ = scenario.write(seed, tmp_path, root=PACKAGE,
                              marker_dir=PACKAGE / 'models' / 'markers')
    result = subprocess.run(['gz', 'sdf', '-k', str(world)], capture_output=True, text=True,
                            timeout=120)
    assert result.returncode == 0, result.stdout + result.stderr
    assert 'Valid' in result.stdout
