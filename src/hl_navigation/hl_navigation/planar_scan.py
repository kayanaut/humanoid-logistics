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
A planar scan from the 3D LiDAR cloud, for AMCL: the nearest return per bearing in a height band.

The band leaves out the floor below and the space above the walls. Points are in base_footprint
(x ahead, y left, z up from the floor [m]), so the scan is level however the pelvis sways.
"""

import math

import numpy as np


def beam_angles(beams):
    """Return angle_min and angle_increment [rad]: beam i points to the middle of bin i."""
    increment = 2.0 * math.pi / beams
    return -math.pi + increment / 2.0, increment


def ranges(points, beams, min_height, max_height, range_min, range_max):
    """Return the nearest horizontal range per bearing bin [m]; +inf where nothing returned."""
    result = np.full(beams, np.inf, np.float32)
    points = np.asarray(points, np.float64).reshape(-1, 3)
    points = points[(points[:, 2] >= min_height) & (points[:, 2] <= max_height)]
    distance = np.hypot(points[:, 0], points[:, 1])
    keep = (distance >= range_min) & (distance <= range_max)
    points, distance = points[keep], distance[keep]
    bearing = np.arctan2(points[:, 1], points[:, 0])
    bins = np.floor((bearing + math.pi) / (2.0 * math.pi) * beams).astype(np.int64) % beams
    np.minimum.at(result, bins, distance.astype(np.float32))
    return result
