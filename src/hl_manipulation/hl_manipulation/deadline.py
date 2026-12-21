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
"""Deadlines that count simulation time, so host load cannot change a skill's outcome."""

import time

# A trial keeps at least a fifth of real time under load; a run slower than a tenth has stalled.
WALL_FACTOR = 10.0


class Deadline:
    """Expire after `timeout` seconds on the ROS clock, or when that clock stalls."""

    def __init__(self, clock, timeout, *, wall=time.monotonic):
        self._clock = clock
        self._wall = wall
        self.timeout = float(timeout)
        self._start = self._now()
        self._wall_start = wall()

    def _now(self):
        return self._clock.now().nanoseconds * 1e-9

    def elapsed(self):
        """Seconds of simulation time since the start."""
        now = self._now()
        # The ROS clock reads zero until the first /clock message: start counting there.
        if self._start <= 0.0 < now:
            self._start = now
        return now - self._start

    def stalled(self):
        """Return True if the ROS clock ran slower than a tenth of real time."""
        return self._wall() - self._wall_start > WALL_FACTOR * self.timeout

    def expired(self):
        """Return True once either limit has passed."""
        return self.elapsed() > self.timeout or self.stalled()

    def describe(self):
        """Say which limit ended the wait, for the failure reason."""
        if self.elapsed() > self.timeout:
            return f'{self.timeout:g} s of simulation time passed'
        return f'simulation advanced only {self.elapsed():.1f} s in {WALL_FACTOR:g} x ' \
               f'{self.timeout:g} s of real time'
