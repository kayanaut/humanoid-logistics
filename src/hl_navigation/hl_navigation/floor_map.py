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
The floor map of the hall, drawn from the scenario: what a surveyor would have measured once.

The map holds the table and the truck, and as a light shade the dock leveler. Everything else in
the hall, for example a pallet, is unknown to it, and the robot has to see it with the LiDAR.
A fixed world, such as the P3 hall, gives its static boxes instead (world_furniture).

For AMCL, the furniture is hollow: an occupied outline around unknown cells. AMCL scores a scan
point by its distance to the nearest occupied cell, so a point deep inside solid furniture fits as
well as one on its edge, and the pose slides towards the furniture.
"""

import math
import pathlib
import xml.etree.ElementTree as ET

import numpy as np
import yaml

RESOLUTION = 0.05        # m per cell
FREE, OCCUPIED = 254, 0  # grey levels of the map image
MARK = 230               # of what lies flush in the floor; map_server reads it as free
UNKNOWN = 128            # between the two thresholds of the map


def draw(bounds, furniture, marks=(), resolution=RESOLUTION, hollow=False):
    """Return the map image; row 0 is the far side (largest y), as map_server expects."""
    x_min, y_min, x_max, y_max = bounds
    x, y = np.meshgrid(np.arange(x_min + resolution / 2.0, x_max, resolution),
                       np.arange(y_min + resolution / 2.0, y_max, resolution))
    image = np.full(x.shape, FREE, np.uint8)
    for _, (cx, cy, yaw), (length, width), grey in (
            *((*item, MARK) for item in marks), *((*item, OCCUPIED) for item in furniture)):
        ahead = math.cos(yaw) * (x - cx) + math.sin(yaw) * (y - cy)
        aside = -math.sin(yaw) * (x - cx) + math.cos(yaw) * (y - cy)
        # Half a cell more, so that no part of an edge cell counts as free.
        margin = resolution / 2.0
        image[(abs(ahead) <= length / 2.0 + margin) & (abs(aside) <= width / 2.0 + margin)] = grey
    if hollow:
        solid = np.pad(image == OCCUPIED, 1)
        image[solid[1:-1, 1:-1] & solid[:-2, 1:-1] & solid[2:, 1:-1] &
              solid[1:-1, :-2] & solid[1:-1, 2:]] = UNKNOWN
    return image[::-1]


def world_furniture(world):
    """Return the static boxes of an SDF world as (name, (x, y, yaw), (length, width))."""
    furniture = []
    for model in ET.parse(world).getroot().iter('model'):
        if (model.findtext('static') or '').strip() != 'true':
            continue
        size = model.find('link/collision/geometry/box/size')
        if size is None:
            continue
        x, y, _, _, _, yaw = map(float, (model.findtext('pose') or '0 0 0 0 0 0').split())
        length, width, _ = map(float, size.text.split())
        furniture.append((model.get('name'), (x, y, yaw), (length, width)))
    return furniture


def write(directory, bounds, furniture, marks=(), resolution=RESOLUTION, name='map',
          hollow=False):
    """Write <name>.pgm and <name>.yaml for nav2_map_server; return the path of the yaml."""
    image = draw(bounds, furniture, marks, resolution, hollow)
    directory = pathlib.Path(directory)
    height, width = image.shape
    (directory / f'{name}.pgm').write_bytes(
        f'P5\n{width} {height}\n255\n'.encode() + image.tobytes())
    path = directory / f'{name}.yaml'
    path.write_text(yaml.safe_dump({
        'image': f'{name}.pgm', 'mode': 'trinary', 'resolution': resolution,
        'origin': [float(bounds[0]), float(bounds[1]), 0.0], 'negate': 0,
        'occupied_thresh': 0.65, 'free_thresh': 0.25}))
    return path
