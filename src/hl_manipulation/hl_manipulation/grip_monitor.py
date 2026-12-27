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
Notice from the joint angles that a box left the hands of a physics grasp (hazard H27).

The arm references squeeze past the box faces. While the box is there, it holds the palms apart;
without it they close. A real robot measures the same joint angles.
"""

import numpy as np

LOST_CLOSING_M = 0.010   # the palms closing this much below their gap at the grasp
LOST_TIME_S = 0.3        # for this long


def palm_gap(kin, joints):
    """Return the distance [m] between the palms at the joint positions {name: rad}."""
    palms = kin.palms(kin.vector(joints))
    return float(np.linalg.norm(palms['left'].translation - palms['right'].translation))


class GripMonitor:
    """Watches the gap of the palms that hold one box."""

    def __init__(self, gap_m):
        self.gap_m = gap_m          # at the grasp
        self.opening = False        # the hands open on purpose
        self._closed_since = None   # s

    def lost(self, gap_m, now_s):
        """Return True when the palms have stayed closed long enough."""
        if self.opening or gap_m > self.gap_m - LOST_CLOSING_M:
            self._closed_since = None
            return False
        if self._closed_since is None:
            self._closed_since = now_s
        return now_s - self._closed_since >= LOST_TIME_S
