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

"""Deterministic collision-aware IK used by the manipulation server and offline replays."""

import numpy as np

from .kinematics import UPPER_BODY_JOINTS

# Two limits keep a failed search short. Both count work instead of time, so the same inputs give
# the same joint target on every host.
RESEED_ITERATIONS = 60     # solutions with clearance converge within 42 iterations
GOOD_ENOUGH_AFTER = 200    # attempts, then MINIMUM_CLEARANCE is enough
MINIMUM_CLEARANCE = 0.005  # m between the robot, its body and a held box


class IKPlanningError(RuntimeError):
    """IK found no solution that met the saved joint and collision-clearance limits."""

    def __init__(self, message, replay_case):
        super().__init__(message)
        self.replay_case = replay_case


def _pose_record(pose):
    return {'translation': np.asarray(pose.translation, float).tolist(),
            'rotation': np.asarray(pose.rotation, float).tolist()}


def solve_clear_ik(kin, collision_model, disabled_collisions, targets, q0, *,
                   use_waist=False, free_normal_roll=False, max_reseeds=180,
                   preferred_clearance=MINIMUM_CLEARANCE, collision_obstacles=(),
                   allowed_obstacle_links=(), minimum_joint_margins=None,
                   nominal=None, seed=42, stage='ik', stats=None):
    """Return a collision-clear IK solution or raise a replayable planning error."""
    q0 = np.asarray(q0, float)
    minimum_joint_margins = minimum_joint_margins or {}
    allowed_obstacle_links = tuple(allowed_obstacle_links)
    collision_obstacles = tuple(collision_obstacles)

    def joint_margins_satisfied(q):
        for name, margin in minimum_joint_margins.items():
            index = UPPER_BODY_JOINTS.index(name)
            if (q[index] < kin.lower[index] + margin or
                    q[index] > kin.upper[index] - margin):
                return False
        return True

    def body_clearance(q):
        positions = dict(zip(UPPER_BODY_JOINTS, q))
        distances = collision_model.self_collision_distances(positions, disabled_collisions)
        clearance = min((distance for distance, _, _ in distances), default=float('inf'))
        for obstacle in collision_obstacles:
            for distance, link, _ in collision_model.distances(positions, [obstacle]):
                if not any(touch_link in link for touch_link in allowed_obstacle_links):
                    clearance = min(clearance, distance)
        return clearance

    result = kin.ik(targets, q0, use_waist=use_waist,
                    free_normal_roll=free_normal_roll, margin=0.02)
    if stats is not None:
        stats.clear()
        stats.update({'initial_ik_attempts': 1, 'reseed_attempts': 0})
    best = None
    best_clearance = float('-inf')
    saw_ik_solution = result.success
    if result.success and joint_margins_satisfied(result.q):
        best, best_clearance = result, body_clearance(result.q)
        if best_clearance >= preferred_clearance:
            if stats is not None:
                stats['best_clearance_m'] = float(best_clearance)
            return result.q

    rng = np.random.default_rng(seed)
    if nominal is None:
        nominal = q0
    nominal = np.asarray(nominal, float)
    for reseed_index in range(max_reseeds):
        if reseed_index >= GOOD_ENOUGH_AFTER and best_clearance >= MINIMUM_CLEARANCE:
            break
        if stats is not None:
            stats['reseed_attempts'] = reseed_index + 1
        candidate_seed = q0.copy()
        candidate_seed[1:] += rng.normal(0.0, 0.65, len(candidate_seed) - 1)
        if use_waist:
            candidate_seed[0] += rng.normal(0.0, 0.45)
        candidate_seed = np.clip(candidate_seed, kin.lower + 0.02, kin.upper - 0.02)
        candidate = kin.ik(
            targets, candidate_seed, use_waist=use_waist, nominal=nominal,
            posture_weight=0.2, free_normal_roll=free_normal_roll, margin=0.02,
            max_iterations=RESEED_ITERATIONS)
        if not candidate.success:
            continue
        saw_ik_solution = True
        if not joint_margins_satisfied(candidate.q):
            continue
        clearance = body_clearance(candidate.q)
        if clearance > best_clearance:
            best, best_clearance = candidate, clearance
        if clearance >= preferred_clearance:
            if stats is not None:
                stats['best_clearance_m'] = float(clearance)
            return candidate.q

    case = {
        'stage': stage,
        'targets': {side: _pose_record(pose) for side, pose in targets.items()},
        'start_q': q0.tolist(),
        'nominal_q': nominal.tolist(),
        'use_waist': bool(use_waist),
        'free_normal_roll': free_normal_roll,
        'max_reseeds': int(max_reseeds),
        'seed': int(seed),
        'preferred_clearance_m': float(preferred_clearance),
        'minimum_joint_margins_rad': {key: float(value)
                                      for key, value in minimum_joint_margins.items()},
        'allowed_obstacle_links': list(allowed_obstacle_links),
        'disabled_collisions': sorted([sorted(pair) for pair in disabled_collisions]),
        'collision_obstacles': [
            {'name': obstacle.name, 'size_m': np.asarray(obstacle.size, float).tolist(),
             'pose': _pose_record(obstacle.pose)} for obstacle in collision_obstacles],
        'ik_succeeded_before_clearance': bool(saw_ik_solution),
        'best_clearance_m': (None if best is None else float(best_clearance)),
        'best_q': (None if best is None else np.asarray(best.q, float).tolist()),
        'reseed_attempts': (stats.get('reseed_attempts', 0) if stats is not None else None),
    }
    if best is not None and best_clearance >= MINIMUM_CLEARANCE:
        if stats is not None:
            stats['best_clearance_m'] = float(best_clearance)
        return best.q
    if best is not None:
        clearance_type = ('robot and attached-object clearance' if collision_obstacles
                          else 'self-collision clearance')
        message = (f'IK {clearance_type} is {best_clearance:.3f} m; '
                   'need at least 0.005 m')
        raise IKPlanningError(message, case)
    if minimum_joint_margins and saw_ik_solution:
        requirements = ', '.join(
            f'{name} needs {margin:.3f} rad from its limits'
            for name, margin in minimum_joint_margins.items())
        raise IKPlanningError(f'IK could not preserve tracking margin: {requirements}', case)
    message = (f'IK failed (position {result.position_error:.3f} m, '
               f'orientation {np.degrees(result.orientation_error):.1f} deg)')
    raise IKPlanningError(message, case)
