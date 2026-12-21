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
"""The IK search must stay short when it fails, and must never accept an unsafe grasp."""

from types import SimpleNamespace

from hl_manipulation import ik_planner
from hl_manipulation.ik_planner import IKPlanningError, solve_clear_ik
import numpy as np
import pytest


class Arms:
    """Answers every IK attempt from a list of clearances [m]; None is a miss."""

    lower, upper = np.full(15, -3.0), np.full(15, 3.0)

    def __init__(self, clearances):
        self.clearances, self.iterations = clearances, []

    def ik(self, _targets, q0, *, max_iterations=400, **_options):
        self.iterations.append(max_iterations)
        index = min(len(self.iterations), len(self.clearances)) - 1
        self.current = self.clearances[index]
        return SimpleNamespace(success=self.current is not None, q=q0, position_error=0.1,
                               orientation_error=0.1)

    def self_collision_distances(self, _positions, _disabled):
        return [(self.current, 'arm', 'torso')]


def search(clearances, **options):
    arms, stats = Arms(clearances), {}
    solve_clear_ik(arms, arms, [], {}, np.zeros(15), stats=stats, **options)
    return stats


def test_only_the_first_attempt_gets_all_iterations():
    arms = Arms([None])
    with pytest.raises(IKPlanningError):
        solve_clear_ik(arms, arms, [], {}, np.zeros(15), max_reseeds=500)
    assert arms.iterations == [400] + 500 * [ik_planner.RESEED_ITERATIONS]


def test_a_safe_solution_ends_a_long_search():
    stats = search([None, 0.009, 0.004], max_reseeds=500, preferred_clearance=0.015)
    assert stats == {'initial_ik_attempts': 1, 'reseed_attempts': ik_planner.GOOD_ENOUGH_AFTER,
                     'best_clearance_m': 0.009}


def test_an_unsafe_solution_does_not():
    with pytest.raises(IKPlanningError, match='clearance is 0.004 m') as error:
        search([None, 0.004], max_reseeds=500, preferred_clearance=0.015)
    assert error.value.replay_case['reseed_attempts'] == 500
