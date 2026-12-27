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
"""The Place skill: carry the box to its slot, set it down, let go and check it."""

import math

from hl_msgs.action import Place
import numpy as np
import pinocchio as pin

from . import assist
from .geometry import pose_se3, wrap
from .grasp_planner import ASSIST_TOUCH_LINKS, ASSISTED_WRIST_JOINT_MARGINS
from .kinematics import palm_targets, yaw_of
from .verification import pose_matches, verify_placed
from .waiting import SKILL_ERRORS, wait_for

# (name, lift above the slot [m], progress)
PLACE_STAGES = [('carry', 0.08, 0.15), ('above_slot', 0.06, 0.42), ('lower', 0.0, 0.65)]
ALIGNMENT_ATTEMPTS = 3
ALIGNED_POSITION = 0.015         # m, before the box is released
ALIGNED_YAW = math.radians(2.0)


class PlaceSkill:
    """Runs one Place goal. `node` is the skill server, which holds the measured state."""

    action = Place

    def __init__(self, node):
        self.node = node
        self.motion = node.motion
        self.planner = node.planner
        self.q_above = None      # joint target with the box above its slot

    async def run(self, handle, result):
        node = self.node
        mode = result.grasp_mode
        wait_for(lambda: node.joints is not None and node.scenario is not None,
                 'scenario and joint states')
        record = node.scenario
        if node.box_pose is None:
            raise RuntimeError('box ground truth is unavailable')
        size = node.box_size(handle.request.object_size, record.box.size)
        target_pose = node.goal_pose(handle.request.target_pose)
        base = node.base_pose()
        target = base.inverse() * pose_se3(target_pose)
        node.scene.apply(record, base, include_box=False,
                         support_contacts=node.scene.support_contacts(record))
        self.motion.acquire_arms()
        q = self.motion.settled_positions()

        released = mode == 'assisted' and assist.in_state(node, 'detached')
        already_placed = released and pose_matches(node.box_pose, target_pose)
        if released and not already_placed:
            raise RuntimeError(
                'assisted box is already released outside the target; regrasp recovery is '
                'required')
        if mode == 'assisted' and not already_placed:
            if node.attached_box is None:
                box_local = base.inverse() * pose_se3(node.box_pose)
                node.attached_box = self.planner.attached_box(record.box.name, size, box_local, q)
            try:
                await self._carry_assisted(handle, record, size, target, q)
                await self._align(handle, record, size, target)
            except SKILL_ERRORS:
                await self._raise_again(handle, record, target)
                raise
            assist.release(node, record.box.name, size, base)
        elif mode == 'physics':
            await self._carry_physics(handle, record, size, target, q)

        q = self.motion.settled_positions()
        q = self.motion.ik(self.planner.retreat_targets(q, assisted=mode == 'assisted'), q,
                           use_waist=True, stage='place_retreat')
        await self.motion.stage(handle, Place, 'retreat', 0.90, q, mode=mode)
        verify_placed(node, target_pose)
        result.is_placed = True
        result.final_pose.header.frame_id = node.frame
        result.final_pose.pose = node.box_pose

    async def _move_held_box(self, handle, record, size, box_local, q, name, progress, *,
                             stage=None, center=None):
        """Move both hands so that the held box reaches box_local; return the joint target."""
        node = self.node
        q = self.motion.ik(
            self.planner.grasp_targets(node.box_in_palm, box_local), q, use_waist=True,
            free_normal_roll=False,
            collision_obstacles=(self.planner.box_obstacle(record.box.name, size, box_local),),
            allowed_obstacle_links=ASSIST_TOUCH_LINKS,
            minimum_joint_margins=ASSISTED_WRIST_JOINT_MARGINS,
            stage=stage or f'place_{name}')
        await self.motion.stage(
            handle, Place, name, progress, q, mode='assisted', mass=record.box.mass,
            center=box_local.translation if center is None else center, squeezing=True,
            attached_object=node.attached_box, allowed_obstacle_links=ASSIST_TOUCH_LINKS)
        return q

    async def _carry_assisted(self, handle, record, size, target, q):
        self.q_above = None
        for name, lift, progress in PLACE_STAGES:
            box_local = target.copy()
            box_local.translation[2] += lift
            q = await self._move_held_box(handle, record, size, box_local, q, name, progress,
                                          center=target.translation)
            if self.q_above is None:
                self.q_above = q

    async def _raise_again(self, handle, record, target):
        """After a failure, lift the held box off the deck, so that the robot can step back."""
        if self.q_above is None or self.node.estop_engaged or handle.is_cancel_requested:
            return
        try:
            await self.motion.stage(
                handle, Place, 'raise_again', 0.15, self.q_above, mode='assisted',
                mass=record.box.mass, center=target.translation, squeezing=True,
                attached_object=self.node.attached_box,
                allowed_obstacle_links=ASSIST_TOUCH_LINKS)
        except SKILL_ERRORS as error:
            self.node.get_logger().warning(f'the box stays at the deck: {error}')

    async def _align(self, handle, record, size, target):
        """Correct what remains of the position and yaw error before letting go."""
        for attempt in range(ALIGNMENT_ATTEMPTS):
            q = self.motion.positions()
            actual = self.planner.attached_pose(q, self.node.attached_box)
            error = target.translation - actual.translation
            yaw_error = wrap(yaw_of(target.rotation) - yaw_of(actual.rotation))
            if np.linalg.norm(error) <= ALIGNED_POSITION and abs(yaw_error) <= ALIGNED_YAW:
                return
            corrected = target.copy()
            corrected.translation += 0.8 * error
            corrected.rotation = pin.rpy.rpyToMatrix(
                0.0, 0.0, yaw_of(target.rotation) + 0.8 * yaw_error)
            self.node.get_logger().info(
                f'assist placement adjustment {attempt + 1}: '
                f'position error={np.round(error, 3).tolist()} m in the pelvis frame, '
                f'yaw error={math.degrees(yaw_error):.1f} degrees')
            await self._move_held_box(
                handle, record, size, corrected, q, f'align_{attempt + 1}',
                0.72 + attempt * 0.02, stage=f'place_alignment_{attempt + 1}')

    async def _carry_physics(self, handle, record, size, target, q):
        # Physics-only placement removes hand contact gradually, then confirms the
        # released box settles inside the slot before reporting success.
        heading = math.atan2(target.translation[1], target.translation[0])
        contact_offset = self.node.settings['place_contact_offset']
        for name, lift, progress in PLACE_STAGES:
            q = self.motion.ik(
                palm_targets(target, size, lift=lift, squeeze=self.node.settings['squeeze_m'],
                             heading=heading, contact_offset=contact_offset), q,
                use_waist=True, free_normal_roll=True, stage=f'place_{name}')
            await self.motion.stage(handle, Place, name, progress, q, mode='physics',
                                    mass=record.box.mass, center=target.translation,
                                    squeezing=True)
        q = self.motion.ik(
            palm_targets(target, size, standoff=0.03, contact_offset=contact_offset), q,
            use_waist=True, stage='place_release')
        if self.node.grip is not None:
            self.node.grip.opening = True    # a closing gap no longer means a lost box
        await self.motion.stage(handle, Place, 'release', 0.78, q, mode='physics')
        self.node.let_box_go()
