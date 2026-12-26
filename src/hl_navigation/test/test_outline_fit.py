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
"""The fit of the truck walls recovers an error of the robot's pose, or says that it cannot."""

import math

from hl_navigation import outline_fit
import numpy as np
import pytest

TRUCK = {'front_x': 0.15, 'depth': 0.80, 'width': 1.50}
STATION = (0.4, 2.4, math.pi / 2)
FACES = outline_fit.truck_faces(TRUCK, STATION)
TRUE = np.array([0.4, 2.0])            # the robot in front of the truck


def scan(names=('back', 'left', 'right'), count=120, noise=0.003, seed=0):
    """Return points on some walls, as a sensor with `noise` [m] sees them."""
    rng = np.random.default_rng(seed)
    points = []
    for face in FACES:
        if face.name in names:
            share = rng.uniform(0.02, 0.98, count)[:, None]
            points.append(np.array(face.start) + share * np.subtract(face.end, face.start))
    return np.concatenate(points) + rng.normal(0.0, noise, (count * len(names), 2))


def believe(points, pose, shift, turn):
    """Return points and pose as a robot with a wrong pose sees them."""
    c, s = math.cos(turn), math.sin(turn)
    rotation = np.array([[c, -s], [s, c]])
    return (points - pose) @ rotation.T + pose + shift, pose + shift


@pytest.mark.parametrize('shift, degrees', [
    ((0.0, 0.0), 0.0), ((0.12, -0.08), 4.0), ((-0.15, 0.10), -5.0), ((0.05, 0.15), 2.0)])
def test_the_fit_recovers_the_error_of_the_pose(shift, degrees):
    points, centre = believe(scan(), TRUE, np.array(shift), math.radians(degrees))
    result = outline_fit.fit(points, centre, FACES)
    assert result.good, result.reason
    # A place on the truck, told in the map, comes out where the robot believes it.
    slot = np.array([0.4, 2.73])
    believed_slot = believe(slot[None], TRUE, np.array(shift), math.radians(degrees))[0][0]
    x, y, yaw = result.to_believed(*slot, math.pi / 2)
    assert np.allclose((x, y), believed_slot, atol=0.004)
    assert yaw == pytest.approx(math.pi / 2 + math.radians(degrees), abs=math.radians(0.3))


def test_one_wall_cannot_fix_both_directions():
    points, centre = believe(scan(('back',)), TRUE, np.array([0.05, 0.05]), 0.0)
    result = outline_fit.fit(points, centre, FACES)
    assert not result.good and result.reason


def test_points_beside_the_walls_are_no_fit():
    rng = np.random.default_rng(1)
    points = rng.uniform((-0.3, 2.2), (1.1, 3.4), (300, 2))
    assert not outline_fit.fit(points, TRUE, FACES).good
    assert not outline_fit.fit(np.zeros((3, 2)), TRUE, FACES).good


def test_only_walls_reach_the_band():
    points = np.array([[0.0, 0.0, 0.02], [0.4, 2.6, 0.82], [0.4, 3.35, 1.2], [1.0, 1.0, 2.4]])
    assert outline_fit.wall_points(points).tolist() == [[0.4, 3.35]]
