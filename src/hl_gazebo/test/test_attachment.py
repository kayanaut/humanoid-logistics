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
"""A lost Gazebo report must not leave the box attached without the skills knowing."""

from hl_gazebo.attachment import AttachmentRequest


class Joint:
    """Gazebo's DetachableJoint: one report per change, silent when nothing changes."""

    def __init__(self, lose=0):
        self.attached = False
        self.lose = lose

    def command(self, name):
        wanted = name == 'attach'
        if wanted == self.attached:
            return None
        self.attached = wanted
        if self.lose:
            self.lose -= 1
            return None
        return 'attached' if wanted else 'detached'


def run(joint, request, first, until=10.0):
    """Drive both sides and return the reports that the skills see, with their times."""
    seen, now, command = [], 0.0, first
    while now < until:
        while command:
            report = joint.command(command)
            command = None
            if report:
                seen.append((now, report))
                command = request.on_report(report, now)
        now += 0.25
        command = request.overdue(now)
    return seen


def test_normal_attach_sends_nothing_extra():
    joint, request = Joint(), AttachmentRequest()
    request.request('attached', 0.0)
    assert run(joint, request, 'attach') == [(0.0, 'attached')]


def test_lost_report_is_recovered():
    """Seen on 2026-12-16, seed 4: attached in Gazebo, but never reported."""
    joint, request = Joint(lose=1), AttachmentRequest()
    request.request('attached', 0.0)
    seen = run(joint, request, 'attach')
    assert joint.attached
    assert [state for _, state in seen] == ['detached', 'attached']
    assert seen[-1][0] <= 1.5


def test_detach_never_attaches_again():
    joint, request = Joint(), AttachmentRequest()
    joint.command('attach')
    joint.lose = 1
    request.request('detached', 0.0)
    run(joint, request, 'detach')
    assert not joint.attached
