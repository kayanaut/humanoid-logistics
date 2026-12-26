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
The space that the robot itself fills: its footprint, and its part of the LiDAR cloud.

Both depend on the arms, which hl_manipulation reports on /hl/manipulation/arms: 'home' (empty
hands beside the body), 'holding' (a box in front of the chest) or 'reaching' (anything else).

The LiDAR hangs upside down in the head and looks down at the arms, the hands and the box. These
returns must neither mark an obstacle nor clear one, because the robot cannot see what lies
behind them. All points are in base_footprint: x ahead, y left, z up from the floor [m].
"""


HOME, HOLDING, REACHING = 'home', 'holding', 'reaching'

# Corners for Nav2. The elbows are the widest part; a held box is narrower, but reaches farther.
# Nav2 drives only with the arms at home or with a box.
FOOTPRINT = {
    HOME: ((0.36, 0.46), (0.36, -0.46), (-0.20, -0.46), (-0.20, 0.46)),
    HOLDING: ((0.54, 0.24), (0.54, -0.24), (0.30, -0.46), (-0.20, -0.46), (-0.20, 0.46),
              (0.30, 0.46)),
}

# A walking robot tucks the lifted box in: box and hands reach 0.38 m ahead, not 0.48 m. With the
# longer shape, Nav2 found no way off the table that the robot had just stepped back from.
TUCKED = ((0.45, 0.24), (0.45, -0.24), (0.30, -0.46), (-0.20, -0.46), (-0.20, 0.46),
          (0.30, 0.46))


def footprint(arms, walking=False):
    """Return the corners for Nav2, or None while the robot must not drive."""
    return TUCKED if walking and arms == HOLDING else FOOTPRINT.get(arms)


# Volumes whose returns belong to the robot: (x_min, x_max, y_min, y_max, z_min, z_max)
LEGS_AND_TORSO = (-0.25, 0.25, -0.30, 0.30, 0.02, 1.60)
# The head LiDAR sees a narrow pelvis-front lip outside the main torso box. Walking lowers its
# returns to 0.707 m in base_footprint, so keep the filter below the static standing volume.
TORSO_FRONT_LIP = (0.25, 0.42, -0.18, 0.18, 0.70, 0.95)
ARMS = {
    HOME: (-0.15, 0.34, -0.48, 0.48, 0.80, 1.40),
    HOLDING: (-0.20, 0.58, -0.45, 0.45, 0.80, 1.45),
    REACHING: (-0.30, 0.90, -0.80, 0.80, 0.60, 1.60),
}


def inside(points, volume):
    x_min, x_max, y_min, y_max, z_min, z_max = volume
    x, y, z = points[:, 0], points[:, 1], points[:, 2]
    return ((x >= x_min) & (x <= x_max) & (y >= y_min) & (y <= y_max) &
            (z >= z_min) & (z <= z_max))


def shows_the_hall(points, arms=HOME):
    """
    Return a mask of the points that do not belong to the robot or to its box.

    Far returns stay: they tell the costmap that an obstacle on the way to them has gone.
    """
    return ~(inside(points, LEGS_AND_TORSO) | inside(points, TORSO_FRONT_LIP) |
             inside(points, ARMS[arms]))
