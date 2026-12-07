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
Minimal URDF kinematics and inertia model (numpy only).

Enough for the description tooling and tests: forward kinematics, composite inertia about a
joint axis (the diagonal of the fixed-base joint-space mass matrix), gravity torque and inertia
validity checks. Pinocchio is the reference implementation: test/test_description.py
cross-checks the two.
"""

from dataclasses import dataclass, field
import math
import xml.etree.ElementTree as ET

import numpy as np

GRAVITY = np.array([0.0, 0.0, -9.81])


def rpy_to_matrix(rpy):
    """Return the rotation for URDF roll-pitch-yaw (fixed axes X, then Y, then Z)."""
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def matrix_to_rpy(rot):
    """Return URDF roll-pitch-yaw for a rotation matrix (inverse of rpy_to_matrix)."""
    sy = -rot[2, 0]
    sy = max(-1.0, min(1.0, sy))
    pitch = math.asin(sy)
    if abs(abs(sy) - 1.0) < 1e-9:
        # Gimbal lock: put the whole residual rotation into yaw.
        roll = 0.0
        yaw = math.atan2(-rot[0, 1], rot[1, 1])
    else:
        roll = math.atan2(rot[2, 1], rot[2, 2])
        yaw = math.atan2(rot[1, 0], rot[0, 0])
    return (roll, pitch, yaw)


def transform(xyz=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0)):
    t = np.eye(4)
    t[:3, :3] = rpy_to_matrix(rpy)
    t[:3, 3] = xyz
    return t


def axis_angle(axis, angle):
    """Return the rotation of `angle` about the unit vector `axis` (Rodrigues)."""
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * (k @ k)


def _floats(text, default):
    if text is None:
        return default
    return tuple(float(v) for v in text.split())


@dataclass
class Geometry:
    kind: str                      # box | sphere | cylinder | mesh
    origin: np.ndarray             # 4x4 in the link frame
    params: dict = field(default_factory=dict)


@dataclass
class Link:
    name: str
    mass: float = 0.0
    com: np.ndarray = field(default_factory=lambda: np.eye(4))   # inertial frame in link frame
    inertia: np.ndarray = field(default_factory=lambda: np.zeros((3, 3)))  # in inertial frame
    collisions: list = field(default_factory=list)
    visuals: list = field(default_factory=list)


@dataclass
class Joint:
    name: str
    kind: str                      # revolute | continuous | prismatic | fixed | ...
    parent: str
    child: str
    origin: np.ndarray
    axis: np.ndarray
    lower: float = 0.0
    upper: float = 0.0
    effort: float = 0.0
    velocity: float = 0.0

    @property
    def actuated(self):
        return self.kind in ('revolute', 'continuous', 'prismatic')


def _origin(elem):
    o = elem.find('origin') if elem is not None else None
    if o is None:
        return transform()
    return transform(_floats(o.get('xyz'), (0, 0, 0)), _floats(o.get('rpy'), (0, 0, 0)))


def _geometry(elem):
    g = elem.find('geometry')
    if g is None or len(g) == 0:
        return None
    shape = g[0]
    return Geometry(shape.tag, _origin(elem), dict(shape.attrib))


class UrdfModel:
    """Kinematic tree of a URDF with a single root link."""

    def __init__(self, urdf_xml):
        root = ET.fromstring(urdf_xml)
        self.name = root.get('name')
        self.links = {}
        self.joints = {}
        for le in root.findall('link'):
            link = Link(le.get('name'))
            inertial = le.find('inertial')
            if inertial is not None:
                link.mass = float(inertial.find('mass').get('value'))
                link.com = _origin(inertial)
                i = inertial.find('inertia')
                ixx, ixy, ixz = (float(i.get(k, 0)) for k in ('ixx', 'ixy', 'ixz'))
                iyy, iyz, izz = (float(i.get(k, 0)) for k in ('iyy', 'iyz', 'izz'))
                link.inertia = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
            link.collisions = [g for g in (_geometry(c) for c in le.findall('collision')) if g]
            link.visuals = [g for g in (_geometry(v) for v in le.findall('visual')) if g]
            self.links[link.name] = link
        for je in root.findall('joint'):
            axis = je.find('axis')
            limit = je.find('limit')
            joint = Joint(
                name=je.get('name'), kind=je.get('type'),
                parent=je.find('parent').get('link'), child=je.find('child').get('link'),
                origin=_origin(je),
                axis=np.array(_floats(axis.get('xyz') if axis is not None else None, (1, 0, 0))))
            if limit is not None:
                joint.lower = float(limit.get('lower', 0))
                joint.upper = float(limit.get('upper', 0))
                joint.effort = float(limit.get('effort', 0))
                joint.velocity = float(limit.get('velocity', 0))
            self.joints[joint.name] = joint
        self.child_joints = {name: [] for name in self.links}
        self.parent_joint = {}
        for joint in self.joints.values():
            self.child_joints[joint.parent].append(joint)
            self.parent_joint[joint.child] = joint
        roots = [name for name in self.links if name not in self.parent_joint]
        if len(roots) != 1:
            raise ValueError(f'expected one root link, found {roots}')
        self.root = roots[0]

    @classmethod
    def from_file(cls, path):
        with open(path, 'rb') as f:
            return cls(f.read())

    @property
    def actuated_joints(self):
        return [j for j in self.joints.values() if j.actuated]

    @property
    def total_mass(self):
        return sum(link.mass for link in self.links.values())

    def forward_kinematics(self, q=None, root_pose=None):
        """Return {link: 4x4 world pose} and {joint: 4x4 joint frame after motion}."""
        q = q or {}
        link_poses = {self.root: np.eye(4) if root_pose is None else root_pose}
        joint_frames = {}
        stack = [self.root]
        while stack:
            parent = stack.pop()
            for joint in self.child_joints[parent]:
                frame = link_poses[parent] @ joint.origin
                joint_frames[joint.name] = frame
                motion = np.eye(4)
                value = q.get(joint.name, 0.0)
                if joint.kind in ('revolute', 'continuous'):
                    motion[:3, :3] = axis_angle(joint.axis, value)
                elif joint.kind == 'prismatic':
                    motion[:3, 3] = joint.axis / np.linalg.norm(joint.axis) * value
                link_poses[joint.child] = frame @ motion
                stack.append(joint.child)
        return link_poses, joint_frames

    def subtree_links(self, link_name):
        out = [link_name]
        for joint in self.child_joints[link_name]:
            out.extend(self.subtree_links(joint.child))
        return out

    def joint_axis_world(self, joint_frames, joint_name):
        joint = self.joints[joint_name]
        frame = joint_frames[joint_name]
        axis = frame[:3, :3] @ (joint.axis / np.linalg.norm(joint.axis))
        return frame[:3, 3], axis

    def axis_inertia(self, joint_name, q=None, link_poses=None, joint_frames=None):
        """
        Return the inertia of the joint's subtree about its axis with all other joints locked.

        For a revolute joint on a fixed base this is the diagonal entry M_jj of the joint-space
        mass matrix (composite rigid body).
        """
        if link_poses is None:
            link_poses, joint_frames = self.forward_kinematics(q)
        p, a = self.joint_axis_world(joint_frames, joint_name)
        total = 0.0
        for name in self.subtree_links(self.joints[joint_name].child):
            link = self.links[name]
            if link.mass <= 0.0:
                continue
            pose = link_poses[name] @ link.com
            rot, c = pose[:3, :3], pose[:3, 3]
            i_world = rot @ link.inertia @ rot.T
            r = c - p
            perp = r - np.dot(r, a) * a
            total += float(a @ i_world @ a) + link.mass * float(np.dot(perp, perp))
        return total

    def gravity_torque(self, joint_name, q=None, link_poses=None, joint_frames=None):
        """Return the joint torque that holds the subtree against gravity (fixed base)."""
        if link_poses is None:
            link_poses, joint_frames = self.forward_kinematics(q)
        p, a = self.joint_axis_world(joint_frames, joint_name)
        torque = 0.0
        for name in self.subtree_links(self.joints[joint_name].child):
            link = self.links[name]
            if link.mass <= 0.0:
                continue
            c = (link_poses[name] @ link.com)[:3, 3]
            # Gravity torque about the axis; the motor must supply the opposite.
            torque += float(np.dot(np.cross(c - p, link.mass * GRAVITY), a))
        return -torque


def principal_moments(inertia):
    return np.sort(np.linalg.eigvalsh(0.5 * (inertia + inertia.T)))


def inertia_problems(inertia, tol=1e-12):
    """Return a list of reasons why an inertia tensor is not physically valid (empty if valid)."""
    problems = []
    if not np.allclose(inertia, inertia.T, atol=1e-12):
        problems.append('not symmetric')
    m = principal_moments(inertia)
    if m[0] <= 0.0:
        problems.append(f'not positive definite (smallest principal moment {m[0]:.3e})')
    if m[0] + m[1] < m[2] - tol:
        problems.append(f'violates triangle inequality ({m[0]:.3e} + {m[1]:.3e} < {m[2]:.3e})')
    return problems


def add_rotor_inertia(inertia, axis, armature):
    """
    Add a rotor's reflected inertia to a link inertia tensor (both in the same frame).

    SDF/gz-physics has no joint armature, so it is approximated by a thin disk fixed to the
    child link: `armature` about the joint axis and armature/2 about the two perpendicular axes.
    The perpendicular part keeps the tensor physically valid (triangle inequality).
    """
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    return inertia + armature * (0.5 * np.eye(3) + 0.5 * np.outer(a, a))
