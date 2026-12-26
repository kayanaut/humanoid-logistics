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
The space that a locomotion skill keeps free, free of ROS.

Nav2 keeps its distance from everything, but the approach and the retreat work 0.30 m from the
furniture, where the collision monitor does not guard them. These skills check the LiDAR cloud
themselves. The cloud has lost the robot and its box (hl_navigation/lidar_filter.py). The map
knows the table and the truck, and a point that lies on them is no obstacle. Every other point
in the zone is something that nobody has surveyed.

An estimated robot pose shifts the whole map against the furniture. Where a node measures a mark on
a piece of furniture, such as the slot on the truck, points also count as furniture if they lie
there once that shift is taken out (to_survey). A box that the robot walks up to shows how high its
table is, so points at that height also count as furniture a little farther out (carries).

All points are in base_footprint: x ahead, y left, z up from the floor [m]. The zone covers the
body of the robot with a margin and grows by the distance that the robot still has to walk.
"""

import math

import numpy as np

BODY_FRONT = 0.30     # m ahead of the base frame: the torso reaches 0.25 m
BODY_BACK = -0.40     # m, behind the legs with a margin of 0.10 m
BODY_SIDE = 0.52      # m, beyond the elbows (0.48 m) with a margin of 0.04 m
SHIFT = 0.10          # m, most that the zone grows to the side: the last alignment is small
DILATION = 1          # cells around the furniture of the map that still count as furniture
SURFACE_CELLS = 3     # the same, for points at the height of a known surface
SURFACE_BAND = 0.03   # m, above and below such a surface
FLOOR = 0.10          # m, as in the collision monitor: lower returns are the floor
CEILING = 1.5         # m
MIN_POINTS = 4        # as in the collision monitor: fewer points are noise


def grow(occupied, cells):
    """Return the grid with its occupied cells grown by `cells` cells."""
    for _ in range(cells):
        padded = np.pad(occupied, 1)
        occupied = (padded[1:-1, 1:-1] | padded[:-2, 1:-1] | padded[2:, 1:-1] |
                    padded[1:-1, :-2] | padded[1:-1, 2:])
    return occupied


class StaticMap:
    """The furniture of the map, as a boolean grid that is slightly larger than the map itself."""

    def __init__(self, occupied, resolution, origin):
        self.occupied = grow(occupied, DILATION)
        self.wide = grow(occupied, SURFACE_CELLS)
        self.resolution, self.origin = resolution, origin

    def explains(self, xy):
        """Return a mask of the points (map frame) that lie on the furniture of the map."""
        return self._marked(self.occupied, xy)

    def carries(self, points, height):
        """Return a mask of the points (map frame) on a surface of this height at the furniture."""
        level = np.abs(points[:, 2] - height) <= SURFACE_BAND
        return level & self._marked(self.wide, points[:, :2])

    def _marked(self, grid, xy):
        column = np.floor((xy[:, 0] - self.origin[0]) / self.resolution).astype(int)
        row = np.floor((xy[:, 1] - self.origin[1]) / self.resolution).astype(int)
        rows, columns = grid.shape
        inside = (row >= 0) & (row < rows) & (column >= 0) & (column < columns)
        mask = np.zeros(len(xy), dtype=bool)
        mask[inside] = grid[row[inside], column[inside]]
        return mask


def to_survey(xy, surveyed, measured):
    """
    Move points (map frame) by the offset between a mark as measured and as the map has it.

    `surveyed` and `measured` are the pose (x, y, yaw) of one mark, such as the slot on the truck.
    """
    turn = surveyed[2] - measured[2]
    c, s = math.cos(turn), math.sin(turn)
    return (xy - np.asarray(measured[:2])) @ np.array([[c, s], [-s, c]]) + surveyed[:2]


def zone(remaining):
    """
    Return the volume (x_min, x_max, y_min, y_max, z_min, z_max) that must stay free.

    `remaining` is what the robot still has to walk, seen from the robot: (ahead, left).
    """
    ahead, left = remaining
    return (BODY_BACK + min(0.0, ahead), BODY_FRONT + max(0.0, ahead),
            -BODY_SIDE + max(-SHIFT, min(0.0, left)), BODY_SIDE + min(SHIFT, max(0.0, left)),
            FLOOR, CEILING)


def nearest_obstacle(points, remaining):
    """
    Return (x, y) of the point in the zone that lies nearest to the base frame, in metres.

    Return None when the zone is free, or when fewer than MIN_POINTS points lie in it.
    """
    x_min, x_max, y_min, y_max, z_min, z_max = zone(remaining)
    x, y, z = points[:, 0], points[:, 1], points[:, 2]
    inside = ((x >= x_min) & (x <= x_max) & (y >= y_min) & (y <= y_max) &
              (z >= z_min) & (z <= z_max))
    if np.count_nonzero(inside) < MIN_POINTS:
        return None
    x, y = x[inside], y[inside]
    nearest = int(np.argmin(np.hypot(x, y)))
    return float(x[nearest]), float(y[nearest])
