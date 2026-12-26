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
"""Poses from simulator truth in the map that the robot believes in."""

from hl_manipulation.geometry import as_seen_by_robot
import numpy as np
import pinocchio as pin


def pose(x, y, z, heading):
    return pin.SE3(pin.rpy.rpyToMatrix(0.0, 0.0, heading), np.array([x, y, z]))


def test_a_localization_error_keeps_the_box_where_the_robot_would_measure_it():
    true_base, box = pose(2.0, 0.1, 0.73, 0.05), pose(2.31, 0.06, 0.85, 0.2)
    believed = pose(1.93, 0.21, 0.72, 0.09)              # about 13 cm and 2 degrees wrong
    seen = as_seen_by_robot(believed, true_base, box)
    assert np.allclose((believed.inverse() * seen).homogeneous,
                       (true_base.inverse() * box).homogeneous)
    assert np.linalg.norm(seen.translation - box.translation) > 0.10


def test_a_true_localization_changes_nothing():
    base, box = pose(1.0, -0.4, 0.73, 1.2), pose(1.3, -0.4, 0.85, 0.3)
    assert np.allclose(as_seen_by_robot(base, base, box).homogeneous, box.homogeneous)
