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
"""A box that leaves the hands of a physics grasp shows in the palm gap (hazard H27)."""

import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

import cell_fixtures as fx  # noqa: E402, I100
from hl_manipulation.grip_monitor import GripMonitor, LOST_TIME_S, palm_gap  # noqa: E402, I100
import numpy as np  # noqa: E402


def feed(monitor, gaps, step_s=0.02):
    """Return the time [s] at which the monitor reports the box lost, or None."""
    for index, gap in enumerate(gaps):
        if monitor.lost(gap, index * step_s):
            return index * step_s
    return None


def test_a_steady_grasp_is_no_loss():
    wobble = 0.30 + 0.008 * np.sin(np.linspace(0.0, 20.0, 500))
    assert feed(GripMonitor(0.30), wobble) is None


def test_opening_the_hands_is_no_loss():
    assert feed(GripMonitor(0.30), np.linspace(0.30, 0.40, 100)) is None


def test_hands_that_open_on_purpose_are_not_watched():
    monitor = GripMonitor(0.30)
    monitor.opening = True      # a release may first move the palms inward
    assert feed(monitor, [0.27] * 100) is None


def test_palms_that_close_and_stay_closed_are_a_loss():
    found = feed(GripMonitor(0.30), [0.30] * 50 + [0.27] * 50)
    assert found is not None
    assert 50 * 0.02 + LOST_TIME_S <= found <= 50 * 0.02 + LOST_TIME_S + 0.05


def test_a_short_jolt_is_no_loss():
    jolt = [0.30] * 20 + [0.28] * int(LOST_TIME_S / 0.02 - 2) + [0.30] * 40
    assert feed(GripMonitor(0.30), jolt + jolt) is None


def test_the_gap_follows_the_joints():
    kin = fx.upper_body_kinematics()
    home = fx.posture('home')
    palms = kin.palms(kin.vector(home))
    expected = np.linalg.norm(palms['left'].translation - palms['right'].translation)
    assert palm_gap(kin, home) == float(expected)
    closer = dict(home, left_shoulder_roll_joint=home.get('left_shoulder_roll_joint', 0.0) - 0.2)
    assert palm_gap(kin, closer) < palm_gap(kin, home)
