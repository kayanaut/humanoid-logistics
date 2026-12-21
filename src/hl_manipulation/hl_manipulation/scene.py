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
"""MoveIt planning scene of the skill server: the cell, the box and the box in the hands."""

from geometry_msgs.msg import Pose
from moveit_msgs.msg import (AllowedCollisionEntry, AttachedCollisionObject, CollisionObject,
                             PlanningScene, PlanningSceneComponents)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from shape_msgs.msg import SolidPrimitive

from . import robot_model
from .geometry import fill_pose
from .grasp_planner import ASSIST_TOUCH_LINKS
from .waiting import call_service, wait_for

PLANNING_FRAME = 'pelvis'


def collision_object(name, size, transform, frame=PLANNING_FRAME):
    """Return a box as a MoveIt collision object."""
    obj = CollisionObject()
    obj.header.frame_id = frame
    obj.id = name
    primitive = SolidPrimitive()
    primitive.type = SolidPrimitive.BOX
    primitive.dimensions = [float(v) for v in size]
    pose = Pose()
    fill_pose(pose, transform)
    obj.primitives.append(primitive)
    obj.primitive_poses.append(pose)
    obj.operation = CollisionObject.ADD
    return obj


def attached_collision_object(attached_box):
    """Return the MoveIt message for a GraspPlanner.attached_box() tuple."""
    name, size, link, relative = attached_box
    attached = AttachedCollisionObject()
    attached.link_name = link
    attached.touch_links = list(ASSIST_TOUCH_LINKS)
    attached.object = collision_object(name, size, relative, frame=link)
    return attached


def _cell_name(index, obstacle):
    return f"cell_{index}_{obstacle.name.replace('/', '_')}"


class PlanningSceneClient:
    """
    Writes the cell into move_group's planning scene, in the pelvis frame.

    The cell stands still and the robot moves, so every skill writes the cell again for the
    base pose that it starts from. Objects keep their names, so MoveIt replaces their poses.
    """

    def __init__(self, node):
        self.node = node
        self.apply_client = node.create_client(ApplyPlanningScene, '/apply_planning_scene',
                                               callback_group=node.callbacks)
        self.get_client = node.create_client(GetPlanningScene, '/get_planning_scene',
                                             callback_group=node.callbacks)

    def support_contacts(self, record):
        """Return the surfaces that the box may touch: the table top and the shelf deck."""
        static, _ = robot_model.scenario_obstacles(record)
        return [_cell_name(index, obstacle) for index, obstacle in enumerate(static)
                if obstacle.name.lower() in ('table/top_collision', 'truck_shelf/deck_collision')]

    def apply(self, record, base, *, include_box=True, attached_box=None, remove_box=False,
              support_contacts=()):
        """Write the cell, and optionally the free or the attached box, for the base pose."""
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        if attached_box:
            scene.robot_state.attached_collision_objects.append(
                attached_collision_object(attached_box))
        # Attaching a world object removes it from the world scene automatically. Sending a
        # second REMOVE for the same ID makes ApplyPlanningScene report failure in MoveIt.
        if remove_box and attached_box is None:
            removal = CollisionObject()
            removal.id = record.box.name
            removal.operation = CollisionObject.REMOVE
            scene.world.collision_objects.append(removal)
        else:
            static, box = robot_model.scenario_obstacles(record)
            to_pelvis = base.inverse()
            scene.world.collision_objects.extend(
                collision_object(_cell_name(index, obstacle), obstacle.size,
                                 to_pelvis * obstacle.pose)
                for index, obstacle in enumerate(static))
            if include_box:
                scene.world.collision_objects.append(
                    collision_object(record.box.name, box.size, to_pelvis * box.pose))
        self._allow_box_contacts(scene, record.box.name, support_contacts)
        self._apply(scene, 'move_group refused the planning scene update')
        if attached_box:
            self._check_attached(record.box.name)

    def release_box(self, name, size, box_local):
        """Detach the box from the hand and put it back into the world where it stands."""
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        attached = AttachedCollisionObject()
        attached.link_name = 'right_wrist_yaw_link'
        attached.object.id = name
        attached.object.operation = CollisionObject.REMOVE
        scene.robot_state.attached_collision_objects.append(attached)
        scene.world.collision_objects.append(collision_object(name, size, box_local))
        self._apply(scene, 'failed to detach the box in the MoveIt planning scene')

    def _apply(self, scene, failure):
        request = ApplyPlanningScene.Request()
        request.scene = scene
        if not call_service(self.apply_client, request).success:
            raise RuntimeError(failure)

    def _check_attached(self, name):
        request = GetPlanningScene.Request()
        request.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_GEOMETRY |
            PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        scene = call_service(self.get_client, request).scene
        world = [obj.id for obj in scene.world.collision_objects]
        attached = [item.object.id for item in scene.robot_state.attached_collision_objects]
        self.node.get_logger().info(
            f'attached planning scene: world={world}, attached={attached}')
        if name not in attached:
            raise RuntimeError(f'move_group did not attach {name} to the hand')

    def _allow_box_contacts(self, scene, box_name, support_contacts=()):
        if not self.get_client.service_is_ready():
            wait_for(self.get_client.service_is_ready,
                     'move_group get_planning_scene service')
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        response = call_service(self.get_client, request)
        matrix = response.scene.allowed_collision_matrix
        names = list(matrix.entry_names)
        rows = list(matrix.entry_values)
        if len(rows) != len(names):
            raise RuntimeError('move_group returned a malformed allowed collision matrix')
        for row in rows:
            row.enabled = (list(row.enabled[:len(names)]) +
                           [False] * max(0, len(names) - len(row.enabled)))
        for name in [box_name, *support_contacts]:
            if name in names:
                continue
            for row in rows:
                row.enabled.append(False)
            new_row = AllowedCollisionEntry()
            new_row.enabled = [False] * (len(names) + 1)
            rows.append(new_row)
            names.append(name)

        box_index = names.index(box_name)
        for index, row in enumerate(rows):
            row.enabled[box_index] = False
            rows[box_index].enabled[index] = False
        for name in {*ASSIST_TOUCH_LINKS, *support_contacts}:
            if name not in names:
                continue
            index = names.index(name)
            rows[box_index].enabled[index] = True
            rows[index].enabled[box_index] = True
        matrix.entry_names = names
        matrix.entry_values = rows
        scene.allowed_collision_matrix = matrix
