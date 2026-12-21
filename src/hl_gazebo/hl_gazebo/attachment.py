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
"""Track whether the box is fixed to the wrist, even if Gazebo's one-time report gets lost."""


class AttachmentRequest:
    """
    Decide when to repeat a request to Gazebo's DetachableJoint system.

    The system reports its state once per change, and ignores a request for the state it already
    has. A report that is sent before the subscriber is connected is lost, and repeating the same
    request cannot bring it back. This class asks for the opposite state first, which forces two
    new reports.
    """

    def __init__(self, report_timeout=1.0):
        self.report_timeout = report_timeout
        self.wanted = None
        self._asked_at = None

    def request(self, state, now):
        """Start waiting for a report of `state`, which is 'attached' or 'detached'."""
        self.wanted = state
        self._asked_at = now

    def on_report(self, state, now):
        """Handle a report; return the command to send next, or None."""
        if self.wanted is None or state == self.wanted:
            self.wanted = None
            return None
        self._asked_at = now
        return 'attach' if self.wanted == 'attached' else 'detach'

    def overdue(self, now):
        """Return the command that forces a new report if the last one is missing."""
        if self.wanted is None or now - self._asked_at < self.report_timeout:
            return None
        self._asked_at = now
        # A lost 'detached' needs no opposite request: never fix the box again to ask for it.
        return 'detach'
