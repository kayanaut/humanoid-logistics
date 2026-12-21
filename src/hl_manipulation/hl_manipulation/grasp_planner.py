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
Joint targets of the pick and place skills, free of ROS.

The skill server and the offline parking sweep (hl_experiments) share this code, so a sweep
tests the same targets, clearances and load compensation that the robot executes.

Box poses are in the pelvis frame. RobotCollision measures distances in the frame on the floor
below the pelvis (base_footprint), so obstacles go through robot_model.pelvis_to_floor().
"""

import numpy as np

from . import robot_model
from .collision import Obstacle
from .ik_planner import MINIMUM_CLEARANCE, solve_clear_ik
from .kinematics import assisted_palm_targets, SIDES, UPPER_BODY_JOINTS

# A single fixed grasp anchor keeps Gazebo's kinematic topology a tree. The other hand follows
# the same rigid-grasp IK targets without adding a second closed-chain constraint.
ASSIST_LINK = 'right_wrist_yaw_link'
ASSIST_LINKS = (ASSIST_LINK,)
ASSIST_TOUCH_LINKS = (
    'left_wrist_yaw_link', 'right_wrist_yaw_link',
    'left_wrist_pitch_link', 'right_wrist_pitch_link',
    'left_wrist_roll_link', 'right_wrist_roll_link',
    'left_rubber_hand', 'right_rubber_hand',
)
REFERENCE_LIMIT_MARGIN = 0.05  # rad, leaves room for trajectory tracking at the hard stops
ASSISTED_WRIST_JOINT_MARGINS = {
    **{f'{side}_wrist_pitch_joint': 0.40 for side in ('left', 'right')},
    **{f'{side}_wrist_yaw_joint': 0.20 for side in ('left', 'right')},
}


class GraspPlanError(RuntimeError):
    """A joint target that the arms cannot hold without a collision."""


def approach_stages(approach_contact_offset=0.0, contact_offset=0.0):
    """Return the moves that bring both palms to the box: (name, palm offsets, progress)."""
    return [
        ('above', {'standoff': 0.08, 'lift': 0.12,
                   'contact_offset': approach_contact_offset}, 0.10),
        ('pre_grasp', {'standoff': 0.05, 'contact_offset': approach_contact_offset}, 0.25),
        ('contact', {'contact_offset': contact_offset}, 0.40),
    ]


def preferred_approach_clearance(stage):
    """Return the self-clearance [m] that the IK search aims for; contact needs the most."""
    return 0.015 if stage == 'contact' else MINIMUM_CLEARANCE


class GraspPlanner:
    """Palm targets, held-box geometry and load-compensated references of both arms."""

    def __init__(self, kin, collision, disabled_collisions, kp, *, squeeze_force_n=40.0,
                 warn=None):
        self.kin = kin
        self.collision = collision
        self.disabled_collisions = disabled_collisions
        self.kp = np.asarray(kp, float)
        self.squeeze_force_n = float(squeeze_force_n)
        self.warn = warn or (lambda _message: None)

    def solve(self, targets, q0, **options):
        """Return a collision-clear IK solution; see ik_planner.solve_clear_ik."""
        return solve_clear_ik(self.kin, self.collision, self.disabled_collisions, targets, q0,
                              **options)

    @staticmethod
    def positions(q):
        """Return {joint: position} of an upper-body joint vector."""
        return dict(zip(UPPER_BODY_JOINTS, q))

    # -- geometry of a held box ------------------------------------------------------------
    def box_in_palms(self, q, box_local):
        """Return the box pose in each palm, as measured at the grasp."""
        palms = self.kin.palms(q)
        return {side: palms[side].inverse() * box_local for side in SIDES}

    @staticmethod
    def grasp_targets(box_in_palm, box_local, *, lift=0.0):
        """Palm targets that preserve the box-to-palm transforms captured at grasp time."""
        if not box_in_palm:
            raise RuntimeError('no grasp transform is available for this box')
        target_box = box_local.copy()
        target_box.translation[2] += lift
        return {side: target_box * box_in_palm[side].inverse() for side in SIDES}

    def attached_box(self, name, size, box_local, q):
        """Return (name, size, link, box pose in the link) of a box fixed to the wrist."""
        link_pose = self.kin.frame(q, ASSIST_LINK)
        return name, np.asarray(size, float), ASSIST_LINK, link_pose.inverse() * box_local

    def attached_pose(self, q, attached_object):
        """Return the pelvis-frame pose of an attached box at joint positions q."""
        _, _, link, relative_pose = attached_object
        return self.kin.frame(q, link) * relative_pose

    @staticmethod
    def box_obstacle(name, size, box_local):
        """Return the box as an obstacle for RobotCollision."""
        return Obstacle(name, np.asarray(size, float), robot_model.pelvis_to_floor(box_local))

    def retreat_targets(self, q, distance=0.04, *, assisted=False):
        """Open angled assisted palms laterally without reaching past the shelf."""
        targets = self.kin.palms(q)
        for side in SIDES:
            target = targets[side].copy()
            if assisted:
                # The inward wrist angle gives the reverse normal a forward
                # component. Near full extension this makes retreat unreachable.
                outward = distance if side == 'left' else -distance
                target.translation += np.array([-0.01, outward, 0.0])
            else:
                target.translation -= distance * target.rotation[:, 2]
            targets[side] = target
        return targets

    @staticmethod
    def approach_targets(box_local, size, offsets):
        """Palm targets of one assisted approach stage."""
        return assisted_palm_targets(box_local, size, **offsets)

    # -- references ------------------------------------------------------------------------
    def clearance(self, positions, attached_object=None, allowed_obstacle_links=()):
        """Return the smallest distance [m] within the robot, and to a box it holds."""
        values = self.positions(positions)
        distances = self.collision.self_collision_distances(values, self.disabled_collisions)
        minimum = min((distance for distance, _, _ in distances), default=float('inf'))
        if attached_object is not None:
            name, size, _, _ = attached_object
            obstacle = self.box_obstacle(name, size,
                                         self.attached_pose(positions, attached_object))
            for distance, robot_link, _ in self.collision.distances(values, [obstacle]):
                if not any(touch_link in robot_link for touch_link in allowed_obstacle_links):
                    minimum = min(minimum, distance)
        return minimum

    def references(self, q, *, mode, mass, center=None, squeezing=False,
                   attached_object=None, allowed_obstacle_links=()):
        """Return joint references that make the PD loop settle at q under its load."""
        palms = self.kin.palms(q)
        wrenches = {}
        for side in SIDES:
            rotation = palms[side].rotation
            force = (-self.squeeze_force_n * rotation[:, 2]
                     if squeezing and mode == 'physics' else np.zeros(3))
            wrenches[side] = np.concatenate([force, np.zeros(3)])
        if mass > 0 and center is not None:
            point_forces = [(link, np.asarray(center, float),
                             np.array([0.0, 0.0, -9.81 * mass / len(ASSIST_LINKS)]))
                            for link in ASSIST_LINKS]
        else:
            point_forces = []
        refs = self.kin.pd_setpoint(q, self.kp, wrenches, point_forces)
        reference_margins = np.full(q.shape, REFERENCE_LIMIT_MARGIN)
        if mode == 'assisted' and mass > 0.0:
            for name, margin in ASSISTED_WRIST_JOINT_MARGINS.items():
                reference_margins[UPPER_BODY_JOINTS.index(name)] = margin
        refs = np.clip(refs, self.kin.lower + reference_margins,
                       self.kin.upper - reference_margins)
        # A loaded PD loop settles at q when commanded to q + load / kp.
        # Re-solving the palm pose at the reference would cancel that bias.

        def clearance(positions):
            return self.clearance(positions, attached_object, allowed_obstacle_links)

        if clearance(q) < MINIMUM_CLEARANCE:
            collision_type = ('robot or attached-object' if attached_object is not None
                              else 'robot self-collision')
            raise GraspPlanError(
                f'IK target is below the 0.005 m {collision_type} clearance')
        if clearance(refs) >= MINIMUM_CLEARANCE:
            return refs

        # Gravity and contact compensation changes the joint goal after IK. Keep as much of
        # that compensation as possible while ensuring MoveIt receives a collision-free target.
        safe, unsafe = 0.0, 1.0
        for _ in range(18):
            scale = (safe + unsafe) / 2.0
            candidate = q + scale * (refs - q)
            if clearance(candidate) >= MINIMUM_CLEARANCE:
                safe = scale
            else:
                unsafe = scale
        if safe <= 1e-3:
            collision_type = ('robot or attached object' if attached_object is not None
                              else 'robot body')
            raise GraspPlanError(f'PD feed-forward target collides with the {collision_type}')
        clearance_description = ('robot and attached-object' if attached_object is not None
                                 else 'self-collision')
        self.warn(f'limited PD feed-forward to {safe:.0%} to preserve '
                  f'{clearance_description} clearance')
        return q + safe * (refs - q)
