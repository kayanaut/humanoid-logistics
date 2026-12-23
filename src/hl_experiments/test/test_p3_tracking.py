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

"""The 1 s averaged velocity error removes the step sway but keeps a steady offset."""

import math
import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))
from p3_tracking import AveragedTracking  # noqa: E402, I100, I101

RATE_HZ = 50.0


def feed(tracking, seconds, error, start_s=0.0):
    for index in range(int(seconds * RATE_HZ)):
        time_s = start_s + index / RATE_HZ
        tracking.add(time_s, *error(time_s))


def test_a_steady_offset_passes_through_the_average():
    tracking = AveragedTracking()
    feed(tracking, 5.0, lambda t: (0.03, -0.04, 0.0))

    result = tracking.rmse()
    assert result['x'] == pytest.approx(0.03)
    assert result['y'] == pytest.approx(0.04)
    assert result['xy'] == pytest.approx(0.05)


def test_sway_at_the_step_rate_averages_out():
    tracking = AveragedTracking()
    # 2 Hz sway of 0.15 m/s amplitude: two whole periods fit into the 1 s window.
    feed(tracking, 10.0, lambda t: (0.0, 0.15 * math.sin(2.0 * math.pi * 2.0 * t), 0.0))

    assert tracking.rmse()['y'] < 0.005


def test_nothing_counts_before_the_first_full_window():
    tracking = AveragedTracking()
    feed(tracking, 0.9, lambda t: (0.1, 0.1, 0.1))

    assert tracking.samples == 0
    assert tracking.rmse()['xy'] is None


def test_a_gap_restarts_the_window():
    tracking = AveragedTracking()
    feed(tracking, 2.0, lambda t: (0.1, 0.0, 0.0))
    counted = tracking.samples
    # Support was attached for 3 s: the next samples must fill a new window first.
    feed(tracking, 0.9, lambda t: (0.5, 0.0, 0.0), start_s=5.0)

    assert tracking.samples == counted
    assert tracking.rmse()['x'] == pytest.approx(0.1)


def test_a_slow_drift_is_not_hidden():
    tracking = AveragedTracking()
    feed(tracking, 10.0, lambda t: (0.0, 0.0, 0.0))
    feed(tracking, 10.0, lambda t: (0.2, 0.0, 0.0), start_s=10.0)

    assert tracking.rmse()['x'] > 0.12
