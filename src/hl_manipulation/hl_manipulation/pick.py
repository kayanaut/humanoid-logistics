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
"""The Pick skill: bring both palms to the box, attach or squeeze it, lift it and check it."""

import math

from hl_msgs.action import Pick
import numpy as np

from . import assist
from .geometry import fill_pose, pose_se3
from .grasp_planner import (approach_stages, ASSIST_TOUCH_LINKS,
                            ASSISTED_WRIST_JOINT_MARGINS, preferred_approach_clearance)
from .kinematics import assisted_approach_seed, palm_targets
from .moveit_executor import MovePlanError
from .verification import verify_holding
from .waiting import SKILL_ERRORS, wait_for

# A box at the edge of the reach needed up to 445 attempts (docs/performance/p2_recovery.md).
MAX_RESEEDS = 500
OFF_THE_TABLE = 0.01      # m: a box that was lifted this far stays in the hands after a failure


class PickSkill:
    """Runs one Pick goal. `node` is the skill server, which holds the measured state."""

    action = Pick

    def __init__(self, node):
        self.node = node
        self.motion = node.motion
        self.planner = node.planner
        self.physics_roll = node.settings['physics_free_roll']
        self.moved = False           # the arms left their start pose in this pick
        self.grasp_height = None     # m, of the box on the table, when the hands closed

    async def run(self, handle, result):
        node, settings = self.node, self.node.settings
        mode = result.grasp_mode
        wait_for(lambda: node.joints is not None and node.scenario is not None
                 and node.box_pose is not None,
                 'scenario, joint states and ground-truth box pose')
        object_pose = node.goal_pose(handle.request.object_pose, allow_default=True)
        record = node.record_with_box_at(object_pose)
        size = node.box_size(handle.request.object_size, record.box.size)
        base = node.base_pose()
        box_world = pose_se3(object_pose)
        supports = node.scene.support_contacts(record)
        # A pause or an E-stop can interrupt a pick after the grasp: then only the lift is left.
        if not assist.in_state(node, 'attached'):
            node.scene.apply(record, base, support_contacts=supports)
            self.motion.acquire_arms()
            self.moved, self.grasp_height = False, None
            try:
                await self._grasp(handle, mode, base.inverse() * box_world, size, settings)
            except SKILL_ERRORS:
                await self._let_go(handle, record, size, base, mode)
                raise
            self.grasp_height = node.box_pose.position.z
        elif self.grasp_height is None:
            raise RuntimeError('a box is attached that this skill did not grasp')
        else:
            self.motion.acquire_arms()
            self.motion.settled_positions()
        try:
            await self._lift(handle, mode, record, size, base, supports)
        except SKILL_ERRORS:
            node.let_box_go()
            await self._let_go(handle, record, size, base, mode)
            raise
        self._log_held(mode, box_world, self.grasp_height)
        result.is_holding = True
        fill_pose(result.grasp_pose.pose, box_world)
        result.grasp_pose.header.frame_id = node.frame

    async def _grasp(self, handle, mode, box_local, size, settings):
        """Bring both palms to the box, and attach or squeeze it."""
        q = self.motion.settled_positions()
        stages = approach_stages(settings['approach_contact_offset'],
                                 settings['contact_offset'])
        if mode == 'assisted':
            await self._approach_assisted(handle, stages, box_local, size)
            assist.attach(self.node)
        else:
            stages.append(('squeeze', {'squeeze': settings['squeeze_m'],
                                       'contact_offset': settings['contact_offset']}, 0.52))
            await self._approach_physics(handle, stages, box_local, size, q)

    async def _lift(self, handle, mode, record, size, base, supports):
        """Lift the box and check that it stays up."""
        node, settings = self.node, self.node.settings
        actual_q = self.motion.positions()
        actual_world = pose_se3(node.box_pose)
        actual_box = base.inverse() * actual_world
        self._log_contact(record, size, actual_q, actual_box)
        lifted = actual_box.copy()
        lifted.translation[2] += (self.grasp_height + settings['lift_m'] -
                                  actual_world.translation[2])
        attached_box = None
        if mode == 'assisted':
            # Both hands follow the measured grasp. Only the right wrist anchors the box.
            node.box_in_palm = self.planner.box_in_palms(actual_q, actual_box)
            attached_box = self.planner.attached_box(record.box.name, size, actual_box, actual_q)
            node.attached_box = attached_box
            node.scene.apply(record, base, include_box=False, attached_box=attached_box,
                             remove_box=True, support_contacts=supports)
            lift_q = self.motion.ik(
                self.planner.grasp_targets(node.box_in_palm, lifted), actual_q,
                use_waist=True, free_normal_roll=False, max_reseeds=MAX_RESEEDS,
                collision_obstacles=(
                    self.planner.box_obstacle(record.box.name, size, lifted),),
                allowed_obstacle_links=ASSIST_TOUCH_LINKS,
                minimum_joint_margins=ASSISTED_WRIST_JOINT_MARGINS,
                stage='pick_lift')
        else:
            lift_q = self.motion.ik(
                palm_targets(lifted, size, squeeze=settings['squeeze_m'],
                             contact_offset=settings['lift_contact_offset']), actual_q,
                use_waist=settings['physics_use_waist'],
                free_normal_roll=self.physics_roll, stage='pick_lift')
        await self.motion.stage(
            handle, Pick, 'lift', 0.70, lift_q, mode=mode, mass=record.box.mass,
            center=lifted.translation, squeezing=(mode == 'physics'),
            attached_object=attached_box,
            allowed_obstacle_links=(ASSIST_TOUCH_LINKS if attached_box else ()))
        if mode == 'physics':
            node.hold_box()
        self.motion.feedback(handle, Pick, 'verify_hold', 0.85,
                             'checking that the box stays lifted for two seconds')
        verify_holding(node, self.grasp_height, timeout=20.0, lost=lambda: (
            not assist.in_state(node, 'attached') if mode == 'assisted' else node.grip is None))
        if mode == 'assisted' and settings['carry_x_m'] > 0.0:
            await self._tuck(handle, record, size, base, attached_box)

    async def _tuck(self, handle, record, size, base, attached_box):
        """
        Bring the held box to `carry_x_m` ahead of the pelvis, before the robot walks with it.

        A walking robot with the box far ahead drifts forward. The target is a distance, not a
        step, so a repeated Pick does not pull the box any closer.
        """
        node, settings = self.node, self.node.settings
        q = self.motion.settled_positions()
        tucked = base.inverse() * pose_se3(node.box_pose)
        tucked.translation[0] = min(tucked.translation[0], settings['carry_x_m'])
        tuck_q = self.motion.ik(
            self.planner.grasp_targets(node.box_in_palm, tucked), q,
            use_waist=True, free_normal_roll=False, max_reseeds=MAX_RESEEDS,
            collision_obstacles=(self.planner.box_obstacle(record.box.name, size, tucked),),
            allowed_obstacle_links=ASSIST_TOUCH_LINKS,
            minimum_joint_margins=ASSISTED_WRIST_JOINT_MARGINS, stage='pick_tuck')
        await self.motion.stage(
            handle, Pick, 'tuck', 0.95, tuck_q, mode='assisted', mass=record.box.mass,
            center=tucked.translation, attached_object=attached_box,
            allowed_obstacle_links=ASSIST_TOUCH_LINKS)

    async def _let_go(self, handle, record, size, base, mode):
        """
        After a failure, open the hands around a box that still stands on the table.

        The robot can then step back without pulling the box along. A box in the air stays
        attached, and the next Pick continues with its lift. After an E-stop or a cancel nothing
        moves.
        """
        node = self.node
        if (mode != 'assisted' or not self.moved or node.estop_engaged or
                handle.is_cancel_requested):
            return
        try:
            if assist.in_state(node, 'attached'):
                if (self.grasp_height is not None and
                        node.box_pose.position.z > self.grasp_height + OFF_THE_TABLE):
                    return
                assist.release(node, record.box.name, size, base)
            q = self.motion.settled_positions()
            q = self.motion.ik(self.planner.retreat_targets(q, assisted=True), q,
                               use_waist=True, stage='pick_let_go')
            await self.motion.stage(handle, Pick, 'let_go', 0.05, q, mode='assisted')
        except SKILL_ERRORS as error:
            node.get_logger().warning(f'the hands stay at the box: {error}')

    async def _approach_assisted(self, handle, stages, box_local, size):
        q = assisted_approach_seed()
        for name, offsets, progress in stages:
            q = self.motion.ik(
                self.planner.approach_targets(box_local, size, offsets), q, use_waist=True,
                free_normal_roll=False, max_reseeds=MAX_RESEEDS,
                preferred_clearance=preferred_approach_clearance(name), stage=f'pick_{name}')
            self.moved = True
            await self.motion.stage(handle, Pick, name, progress, q, mode='assisted')

    async def _approach_physics(self, handle, stages, box_local, size, q):
        # Plan every physics stage before moving, so that a failed squeeze plan never
        # leaves the palms at the box. The fixed palm roll keeps the box level; a free
        # roll is the fallback when no fixed-roll plan keeps 5 mm self-clearance.
        options = self._roll_options()
        for index, free_roll in enumerate(options):
            try:
                plan = self._plan_physics_stages(stages, box_local, size, q, free_roll)
                break
            except MovePlanError:
                if index == len(options) - 1:
                    raise
                self.node.get_logger().info('physics grasp: retrying with a free palm roll')
        self.physics_roll = free_roll
        for (name, _offsets, progress), target in zip(stages, plan):
            await self.motion.stage(handle, Pick, name, progress, target, mode='physics',
                                    squeezing=(name == 'squeeze'))

    def _roll_options(self):
        """Palm-roll settings to try, in order, for a physics grasp."""
        if self.node.settings['physics_free_roll']:
            return (True,)
        return (False, True) if self.node.settings['physics_roll_fallback'] else (False,)

    def _plan_physics_stages(self, stages, box_local, size, q, free_roll):
        """Solve the physics pick stages in order; raise MovePlanError if one fails."""
        plan = []
        for name, offsets, _progress in stages:
            q = self.motion.ik(
                palm_targets(box_local, size, **offsets), q,
                use_waist=self.node.settings['physics_use_waist'], free_normal_roll=free_roll,
                max_reseeds=180, preferred_clearance=0.005, stage=f'pick_{name}')
            plan.append(q)
        return plan

    def _log_contact(self, record, size, q, box_local):
        torso = self.planner.collision.distances(
            self.planner.positions(q),
            [self.planner.box_obstacle(record.box.name, size, box_local)], links=('torso',))[0]
        self.node.get_logger().info(
            f'box at contact in the pelvis frame: {np.round(box_local.translation, 4).tolist()}, '
            f'orientation={np.round(box_local.rotation, 3).tolist()}, torso clearance={torso}')

    def _log_held(self, mode, box_world, grasp_height):
        held = pose_se3(self.node.box_pose)
        tilt = math.degrees(math.acos(float(np.clip(
            held.rotation[:, 2] @ box_world.rotation[:, 2], -1.0, 1.0))))
        self.node.get_logger().info(
            f'P1_HELD mode={mode} '
            f'lift_m={held.translation[2] - grasp_height:.4f} '
            f'tilt_deg={tilt:.2f} free_roll={mode == "physics" and self.physics_roll}')
