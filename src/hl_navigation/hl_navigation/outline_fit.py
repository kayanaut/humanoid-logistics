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
Measure where the robot stands relative to the truck, from the LiDAR points on the truck walls.

AMCL places the robot within a few centimetres of the truth at best, which is too coarse to set a
box down within 3 cm. The truck stands where the floor map says, and its walls rise above the deck.
This module shifts and turns the measured wall points until they lie on the walls of the map. The
result is the error of the robot's pose, so a goal on the map can be moved into the frame in which
the robot believes it stands. It is a 2D point-to-line fit without ROS.
"""

from dataclasses import dataclass
import math

import numpy as np

# Heights above the floor [m] at which only the walls of the truck stand: the deck ends below
# 0.86 m, and the lowest wall ends above 1.55 m.
WALL_BAND = (0.90, 1.50)
GATES = (0.30, 0.20, 0.12, 0.08, 0.05)     # m, the largest distance of a point to its wall
ITERATIONS = 4                             # at each gate
HUBER = 0.01                               # m, a larger distance counts less
INLIER = 0.02                              # m, a point this close lies on the wall
MIN_INLIERS = 40                           # on the back wall and on the side walls together
MIN_SHARE = 0.6                            # of the wall points must lie on a wall
MAX_RMS = 0.012                            # m, of the inliers
BOUNDS = (0.30, math.radians(8.0))         # a larger correction is no fit of this truck


@dataclass(frozen=True)
class Face:
    """A vertical wall face in the map: from `start` to `end`, seen from the `normal` side."""

    name: str
    start: tuple
    end: tuple
    normal: tuple


@dataclass(frozen=True)
class Fit:
    """How to move the believed pose onto the true one, about the robot's believed position."""

    shift: tuple          # m, (x, y) in the map
    turn: float           # rad
    centre: tuple         # m, the believed position of the robot
    rms: float            # m
    inliers: int
    share: float
    good: bool
    reason: str = ''

    def to_believed(self, x, y, yaw):
        """Return a true pose of the map as the robot believes it."""
        c, s = math.cos(self.turn), math.sin(self.turn)
        dx = x - self.centre[0] - self.shift[0]
        dy = y - self.centre[1] - self.shift[1]
        return (self.centre[0] + c * dx + s * dy, self.centre[1] - s * dx + c * dy,
                yaw - self.turn)


def truck_faces(truck, station, thickness=0.03):
    """
    Return the wall faces of the truck.

    `truck` is the `shelf` entry of the scene, `station` the (x, y, yaw) of the place station, and
    `thickness` the thickness of the wall panels [m].
    """
    front, back = truck['front_x'], truck['front_x'] + truck['depth']
    half = truck['width'] / 2.0
    x0, y0, yaw = station
    c, s = math.cos(yaw), math.sin(yaw)

    def point(u, v):
        return (x0 + c * u - s * v, y0 + s * u + c * v)

    def direction(u, v):
        return (c * u - s * v, s * u + c * v)

    faces = [('back', (back, -half), (back, half), (-1, 0)),
             ('back outer', (back + thickness, -half - thickness),
              (back + thickness, half + thickness), (1, 0))]
    for side, sign in (('left', 1), ('right', -1)):
        inner, outer = sign * half, sign * (half + thickness)
        faces += [(side, (front, inner), (back, inner), (0, -sign)),
                  (side + ' outer', (front, outer), (back + thickness, outer), (0, sign)),
                  (side + ' end', (front, inner), (front, outer), (-1, 0))]
    return [Face(name, point(*a), point(*b), direction(*n)) for name, a, b, n in faces]


def wall_points(points, band=WALL_BAND):
    """Return the (x, y) of the map points [N, 3] whose height only walls reach."""
    points = np.asarray(points, float)
    return points[(points[:, 2] > band[0]) & (points[:, 2] < band[1]), :2]


def _match(points, viewpoint, faces):
    """Return (distance to the line, face index) of the nearest visible wall of every point."""
    distance = np.full(len(points), np.inf)
    signed = np.zeros(len(points))
    index = np.full(len(points), -1)
    for i, face in enumerate(faces):
        start, end = np.array(face.start), np.array(face.end)
        normal = np.array(face.normal)
        if normal @ (viewpoint - start) <= 0.0:          # the back of the wall
            continue
        along = end - start
        share = np.clip((points - start) @ along / (along @ along), 0.0, 1.0)
        from_segment = np.linalg.norm(points - (start + share[:, None] * along), axis=1)
        nearer = from_segment < distance
        distance[nearer] = from_segment[nearer]
        signed[nearer] = (points[nearer] - start) @ normal
        index[nearer] = i
    return distance, signed, index


def fit(points, centre, faces):
    """
    Fit wall points [N, 2] to the faces, starting from the believed robot position `centre`.

    The points are in the map as the robot believes it. A poor or ambiguous fit is marked as not
    good, and its reason says why.
    """
    points = np.asarray(points, float).reshape(-1, 2)
    centre = np.asarray(centre, float)
    shift, turn = np.zeros(2), 0.0

    def moved():
        c, s = math.cos(turn), math.sin(turn)
        return (points - centre) @ np.array([[c, s], [-s, c]]) + centre + shift

    def failed(reason):
        return Fit(tuple(shift), turn, tuple(centre), math.inf, 0, 0.0, False, reason)

    if len(points) < MIN_INLIERS:
        return failed('too few points on walls')
    normals = np.array([face.normal for face in faces])
    for gate in GATES:
        for _ in range(ITERATIONS):
            now = moved()
            distance, signed, index = _match(now, centre + shift, faces)
            used = distance < gate
            if used.sum() < 3:
                return failed('no points near a wall')
            normal = normals[index[used]]
            arm = now[used] - centre - shift
            jacobian = np.column_stack(
                [normal, normal[:, 1] * arm[:, 0] - normal[:, 0] * arm[:, 1]])
            residual = signed[used]
            weight = np.minimum(1.0, HUBER / np.maximum(np.abs(residual), 1e-9))
            system = jacobian.T @ (weight[:, None] * jacobian) + 1e-6 * np.eye(3)
            step = np.linalg.solve(system, -jacobian.T @ (weight * residual))
            shift, turn = shift + step[:2], turn + step[2]
    distance, signed, index = _match(moved(), centre + shift, faces)
    inlier = (distance < INLIER)
    count = int(inlier.sum())
    rms = float(math.sqrt(np.mean(signed[inlier] ** 2))) if count else math.inf
    share = count / len(points)
    reason = ''
    names = [faces[i].name for i in index[inlier]]
    back = sum(name.startswith('back') for name in names)
    if count < MIN_INLIERS:
        reason = 'too few points on walls'
    elif share < MIN_SHARE:
        reason = f'only {share:.0%} of the points lie on a wall'
    elif rms > MAX_RMS:
        reason = f'points {rms * 1000:.0f} mm beside the walls'
    elif min(back, count - back) < MIN_INLIERS // 4:
        reason = 'the walls do not fix both directions'
    elif math.hypot(*shift) > BOUNDS[0] or abs(turn) > BOUNDS[1]:
        reason = 'the correction is too large'
    return Fit(tuple(shift), float(turn), tuple(centre), rms, count, share, not reason, reason)
