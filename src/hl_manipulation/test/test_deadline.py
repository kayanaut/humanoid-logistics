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
"""Skill deadlines follow simulation time, whatever the host's speed."""

from hl_manipulation.deadline import Deadline, WALL_FACTOR


class FakeClock:
    """A ROS clock and a wall clock that advance at a chosen real-time factor."""

    def __init__(self, sim=100.0):
        self.sim = sim
        self.real = 0.0

    def now(self):
        return self

    @property
    def nanoseconds(self):
        return int(self.sim * 1e9)

    def wall(self):
        return self.real

    def run(self, real_seconds, rtf):
        self.real += real_seconds
        self.sim += real_seconds * rtf


def test_host_speed_does_not_change_the_outcome():
    """A five-second wait on an eight-second limit passes at every real-time factor."""
    for rtf in (1.0, 0.5, 0.19):
        clock = FakeClock()
        deadline = Deadline(clock, 8.0, wall=clock.wall)
        clock.run(5.0 / rtf, rtf)
        assert not deadline.expired(), rtf
        clock.run(3.1 / rtf, rtf)
        assert deadline.expired(), rtf
        assert 'simulation time passed' in deadline.describe()


def test_stalled_simulation_still_ends_the_wait():
    clock = FakeClock()
    deadline = Deadline(clock, 2.0, wall=clock.wall)
    clock.run(2.0 * WALL_FACTOR - 0.1, 0.0)
    assert not deadline.expired()
    clock.run(0.2, 0.0)
    assert deadline.stalled() and deadline.expired()
    assert 'advanced only 0.0 s' in deadline.describe()


def test_a_late_first_clock_message_does_not_expire_the_wait():
    """Before the first /clock message the ROS clock reads zero."""
    clock = FakeClock(sim=0.0)
    deadline = Deadline(clock, 3.0, wall=clock.wall)
    clock.run(0.5, 0.0)
    assert not deadline.expired()
    clock.sim = 250.0
    assert not deadline.expired()
    clock.run(3.1, 1.0)
    assert deadline.expired()
