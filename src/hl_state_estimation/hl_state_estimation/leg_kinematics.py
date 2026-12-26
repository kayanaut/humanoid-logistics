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

"""Small, dependency-free helpers for stance-foot planar odometry."""

import math
import xml.etree.ElementTree as ElementTree


def _matmul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
                 for i in range(3))


def _matvec(a, v):
    return tuple(a[i][0] * v[0] + a[i][1] * v[1] + a[i][2] * v[2] for i in range(3))


def rpy_matrix(roll, pitch, yaw):
    """Rotation matrix of URDF fixed-axis roll, pitch and yaw."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr))


def axis_angle_matrix(axis, angle):
    """Rotation matrix about a unit axis (Rodrigues)."""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return ((c + x * x * t, x * y * t - z * s, x * z * t + y * s),
            (y * x * t + z * s, c + y * y * t, y * z * t - x * s),
            (z * x * t - y * s, z * y * t + x * s, c + z * z * t))


def parse_chain(urdf, tip, root='pelvis'):
    """Return the joints from root to tip as (name, type, xyz, rotation, axis) tuples."""
    robot = ElementTree.fromstring(urdf)
    by_child = {joint.find('child').get('link'): joint for joint in robot.findall('joint')}
    chain, link = [], tip
    while link != root:
        if link not in by_child:
            raise ValueError(f'no joint chain from {root} to {tip}')
        joint = by_child[link]
        origin = joint.find('origin')
        xyz = tuple(float(v) for v in (origin.get('xyz', '0 0 0') if origin is not None
                                       else '0 0 0').split())
        rpy = tuple(float(v) for v in (origin.get('rpy', '0 0 0') if origin is not None
                                       else '0 0 0').split())
        axis_element = joint.find('axis')
        axis = tuple(float(v) for v in (axis_element.get('xyz') if axis_element is not None
                                        else '1 0 0').split())
        norm = math.sqrt(sum(value * value for value in axis))
        chain.append((joint.get('name'), joint.get('type'), xyz, rpy_matrix(*rpy),
                      tuple(value / norm for value in axis)))
        link = joint.find('parent').get('link')
    return chain[::-1]


def chain_position(chain, positions):
    """Position of the chain tip in the root frame; positions maps joint name to angle."""
    return chain_pose(chain, positions)[0]


def chain_pose(chain, positions):
    """Position and rotation of the chain tip in the root frame."""
    rotation = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    point = (0.0, 0.0, 0.0)
    for name, joint_type, xyz, origin_rotation, axis in chain:
        offset = _matvec(rotation, xyz)
        point = (point[0] + offset[0], point[1] + offset[1], point[2] + offset[2])
        rotation = _matmul(rotation, origin_rotation)
        if joint_type in ('revolute', 'continuous'):
            rotation = _matmul(rotation, axis_angle_matrix(axis, positions[name]))
        elif joint_type != 'fixed':
            raise ValueError(f'unsupported joint type {joint_type} in leg chain')
    return point, rotation


def parse_contacts(urdf, link):
    """Return the collision spheres of a link as (centre, radius) tuples in the link frame."""
    contacts = []
    for element in ElementTree.fromstring(urdf).findall(f"link[@name='{link}']/collision"):
        sphere = element.find('geometry/sphere')
        if sphere is None:
            continue
        origin = element.find('origin')
        xyz = origin.get('xyz', '0 0 0') if origin is not None else '0 0 0'
        contacts.append((tuple(float(v) for v in xyz.split()), float(sphere.get('radius'))))
    if not contacts:
        raise ValueError(f'no contact spheres on {link}')
    return contacts


def pelvis_height(feet, positions, orientation):
    """
    Height of the pelvis above the floor [m], from the lowest contact sphere of any foot.

    feet holds one (chain, contacts) pair per foot. orientation is the pelvis attitude as a
    (x, y, z, w) quaternion; its yaw does not change the result. The lowest sphere is assumed to
    touch a flat floor, so the value is too small while the robot hangs or jumps.
    """
    lowest = math.inf
    for chain, contacts in feet:
        point, rotation = chain_pose(chain, positions)
        for centre, radius in contacts:
            offset = _matvec(rotation, centre)
            sphere = (point[0] + offset[0], point[1] + offset[1], point[2] + offset[2])
            lowest = min(lowest, rotate(orientation, sphere)[2] - radius)
    return -lowest


def rotate(q, vector):
    """Rotate a 3-vector by a ROS-order quaternion (x, y, z, w)."""
    x, y, z, w = q
    vx, vy, vz = vector
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (vx + w * tx + y * tz - z * ty,
            vy + w * ty + z * tx - x * tz,
            vz + w * tz + x * ty - y * tx)


def stance_velocity(previous, current, dt, angular_velocity):
    """Estimate pelvis-frame velocity from a foot assumed fixed in the world."""
    if not math.isfinite(dt) or dt <= 1.0e-5:
        return None
    derivative = tuple((current[index] - previous[index]) / dt for index in range(3))
    wx, wy, wz = angular_velocity
    px, py, pz = tuple((previous[index] + current[index]) * 0.5 for index in range(3))
    return (-derivative[0] - (wy * pz - wz * py),
            -derivative[1] - (wz * px - wx * pz),
            -derivative[2] - (wx * py - wy * px))


def standing_foot(heights, velocities, max_height_difference, max_vertical_speed):
    """
    Side of the one foot that carries the robot, or None.

    heights are the ankle heights in the world [m]; velocities are the pelvis velocities that
    each foot would give. A foot counts if it is within max_height_difference of the lowest one
    and moves vertically no faster than max_vertical_speed; the lowest of those wins. Only one
    foot may count: a swinging foot close to the floor moves forward, and averaging it with the
    standing foot cancelled half of every sideways and backward step.
    """
    lowest = min(heights.values())
    candidates = [side for side, height in heights.items()
                  if side in velocities and height <= lowest + max_height_difference
                  and abs(velocities[side][2]) <= max_vertical_speed]
    return min(candidates, key=heights.get) if candidates else None


def world_to_body_xy(velocity_pelvis, orientation):
    """Rotate pelvis-frame velocity into the yaw-aligned base_footprint frame."""
    world = rotate(orientation, velocity_pelvis)
    x, y, z, w = orientation
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    c, s = math.cos(yaw), math.sin(yaw)
    return c * world[0] + s * world[1], -s * world[0] + c * world[1]


def planar_twist_covariance(variance_x=0.04, variance_y=0.04):
    """Return a valid 6x6 twist covariance for measured planar x and y velocity."""
    diagonal = (variance_x, variance_y, 1.0e6, 1.0e6, 1.0e6, 1.0e6)
    covariance = [0.0] * 36
    for axis, variance in enumerate(diagonal):
        covariance[axis * 6 + axis] = variance
    return covariance
