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
The robot and cell models for offline checks: URDF, postures and the obstacles of a scenario.

Nodes take the URDF from robot_description; scripts and tests build it here from hl_description
with the same xacro arguments as the pinned simulation (without its Gazebo extras).
"""

import functools
import pathlib

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pinocchio as pin
import xacro
import yaml

from .collision import Obstacle, RobotCollision, static_boxes
from .kinematics import UpperBodyKinematics

ARM_LINKS = ('shoulder_roll', 'shoulder_yaw', 'elbow', 'wrist', 'hand')
FOREARM_LINKS = ('elbow', 'wrist', 'hand')
BODY_LINKS = ('hip', 'pelvis', 'knee', 'torso', 'head')


def description_dir():
    return pathlib.Path(get_package_share_directory('hl_description'))


@functools.lru_cache
def robot_urdf():
    return xacro.process_file(str(description_dir() / 'urdf' / 'g1.urdf.xacro'),
                              mappings={'variant': 'pinned', 'sim': 'false'}).toxml()


@functools.lru_cache
def _postures():
    return yaml.safe_load((description_dir() / 'config' / 'postures.yaml').read_text())


def posture(name):
    """Return the joint positions [rad] of a named posture; joints it does not name are 0."""
    return dict(_postures()['postures'][name])


def posture_names():
    return list(_postures()['postures'])


@functools.lru_cache
def _actuators():
    return yaml.safe_load((description_dir() / 'config' / 'joint_actuators.yaml').read_text())


def default_kp(joints):
    """Return the HAL's default PD stiffness [N m/rad] of the joints, in their order."""
    table = _actuators()['joints']
    return np.array([float(table[j]['kp']) for j in joints])


def pelvis_height():
    return float(_postures()['pinned']['pelvis_height'])


@functools.lru_cache
def upper_body_kinematics():
    return UpperBodyKinematics(robot_urdf(), posture('stand'))


@functools.lru_cache
def robot_collision():
    return RobotCollision(robot_urdf(), pelvis_height())


def nominal_base():
    """Return the pelvis pose of a robot that stands at the world origin."""
    return pin.SE3(np.eye(3), np.array([0.0, 0.0, pelvis_height()]))


def base_at(x, y, yaw):
    """Return the world pose of the pelvis for a robot standing at (x, y) [m] with yaw [rad]."""
    return pin.SE3(pin.rpy.rpyToMatrix(0.0, 0.0, yaw), np.array([x, y, pelvis_height()]))


def to_pelvis(world_pose, base=None):
    """Convert [x, y, z, yaw] in the world to an SE3 in the pelvis frame of `base`."""
    x, y, z, yaw = world_pose
    pose = pin.SE3(pin.rpy.rpyToMatrix(0.0, 0.0, yaw), np.array([x, y, z]))
    return (base or nominal_base()).inverse() * pose


def pelvis_to_floor(pose):
    """Convert a pelvis-frame pose to the frame on the floor below it, as RobotCollision uses."""
    result = pose.copy()
    result.translation[2] += pelvis_height()
    return result


def scenario_obstacles(record, config=None):
    """Return the static boxes of a scenario's world (without the ground) and its target box."""
    from hl_gazebo import scenario
    config = config or scenario.load_config(record.name)
    marker_dir = scenario.share_dir() / 'models' / 'markers'
    world = static_boxes(scenario.render_world(record, config, marker_dir))
    x, y, z, yaw = record.box.pose
    target = Obstacle('box', np.array(record.box.size),
                      pin.SE3(pin.rpy.rpyToMatrix(0.0, 0.0, yaw), np.array([x, y, z])))
    return [o for o in world if not o.name.startswith('ground')], target


def clearance(positions, obstacles):
    """Return the smallest (distance [m], robot part, other) of the arms to obstacles and body."""
    robot = robot_collision()
    to_cell = robot.distances(positions, obstacles, ARM_LINKS)[0]
    to_body = robot.self_distances(positions, FOREARM_LINKS, BODY_LINKS)[0]
    return min(to_cell, to_body)
