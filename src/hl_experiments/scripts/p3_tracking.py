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

"""Velocity tracking error averaged over a trailing window, the G3 criterion."""

from collections import deque
import math

# The pelvis speed oscillates at the step rate (about 1.7 Hz), so the gate averages the
# error over 1 s, which spans about 1.7 steps of one foot. The unaveraged RMSE stays in the
# result next to it.
AVERAGING_WINDOW_S = 1.0
# A longer gap between samples (support attached, a stalled clock) restarts the window.
MAX_GAP_S = 0.25


class AveragedTracking:
    """Accumulate the squared mean error of the last window of command minus velocity."""

    def __init__(self, window_s=AVERAGING_WINDOW_S, max_gap_s=MAX_GAP_S):
        self.window_s = window_s
        self.max_gap_s = max_gap_s
        self.samples = 0
        self.squares = [0.0, 0.0, 0.0]
        self._window = deque()
        self._sums = [0.0, 0.0, 0.0]
        self._start_s = None

    def add(self, time_s, error_x, error_y, error_yaw):
        """Add one error sample; count it once a full window precedes it."""
        if self._window and time_s - self._window[-1][0] > self.max_gap_s:
            self._window.clear()
            self._sums = [0.0, 0.0, 0.0]
            self._start_s = None
        if self._start_s is None:
            self._start_s = time_s
        errors = (error_x, error_y, error_yaw)
        self._window.append((time_s, errors))
        for index, value in enumerate(errors):
            self._sums[index] += value
        while self._window[0][0] <= time_s - self.window_s:
            _, old = self._window.popleft()
            for index, value in enumerate(old):
                self._sums[index] -= value
        if time_s - self._start_s < self.window_s:
            return
        count = len(self._window)
        for index in range(3):
            self.squares[index] += (self._sums[index] / count) ** 2
        self.samples += 1

    def rmse(self):
        """Return the x, y, xy and yaw RMSE, or None for each before any full window."""
        if not self.samples:
            return {'x': None, 'y': None, 'xy': None, 'yaw': None}
        x, y, yaw = (math.sqrt(value / self.samples) for value in self.squares)
        return {'x': x, 'y': y, 'xy': math.sqrt(x * x + y * y), 'yaw': yaw}
