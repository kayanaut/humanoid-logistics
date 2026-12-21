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
Box pose from its ArUco markers, free of ROS.

Every visible marker gives one estimate of the box pose. `fuse` trusts a marker by the area it
covers in the image: a marker seen at a grazing angle is small and gives a poor rotation.
"""

import math

import cv2
from hl_gazebo.scenario import FACE_AXES, PANEL_OFFSET
import numpy as np

# Gazebo maps a texture onto a box with a quarter-turn relative to the marker frame of OpenCV.
TEXTURE_TURN = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
AGREEMENT = (0.03, math.radians(10.0))  # m, rad between an estimate and the one of the best marker


def marker_in_box(face, size):
    """Return the 4x4 pose of the marker on `face` in the frame of a box of `size` [m]."""
    axes = np.array(FACE_AXES[face], float).T  # the panel axes as columns
    pose = np.eye(4)
    pose[:3, :3] = axes @ TEXTURE_TURN
    pose[:3, 3] = axes[:, 2] * (np.abs(axes[:, 2]) @ np.asarray(size, float) / 2.0 + PANEL_OFFSET)
    return pose


def depth_point(depth, center, camera):
    """Return the 3D point [m] behind a pixel of the depth image, or None without valid depth."""
    u, v = int(round(float(center[0]))), int(round(float(center[1])))
    height, width = depth.shape[:2]
    if not (4 <= u < width - 4 and 4 <= v < height - 4):
        return None
    values = np.asarray(depth[v-2:v+3, u-2:u+3], float).reshape(-1)
    if depth.dtype == np.uint16:
        values *= 0.001
    valid = values[np.isfinite(values) & (values > 0.2) & (values < 10.0)]
    if valid.size < 5:
        return None
    z = float(np.median(valid))
    return np.array([(center[0] - camera[0, 2]) * z / camera[0, 0],
                     (center[1] - camera[1, 2]) * z / camera[1, 1], z])


def estimates(gray, dictionary, marker_size, camera, distortion, depth, markers, size):
    """
    Return [(image area, 4x4 box pose in the camera frame)] for every visible marker of a box.

    `markers` maps the faces of the box to marker ids, as in the scenario record.
    """
    corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary)
    if ids is None:
        return []
    faces = {int(marker): face for face, marker in markers.items()}
    rotations, translations, _ = cv2.aruco.estimatePoseSingleMarkers(
        corners, marker_size, camera, distortion)
    result = []
    for index, marker in enumerate(ids.reshape(-1)):
        face = faces.get(int(marker))
        if face is None:
            continue
        outline = corners[index][0]
        pose = np.eye(4)
        pose[:3, :3], _ = cv2.Rodrigues(rotations[index][0])
        point = None if depth is None else depth_point(depth, outline.mean(axis=0), camera)
        pose[:3, 3] = translations[index][0] if point is None else point
        result.append((float(cv2.contourArea(outline)),
                       pose @ np.linalg.inv(marker_in_box(face, size))))
    return result


def rotation_angle(a, b):
    """Return the angle [rad] between two rotation matrices."""
    return math.acos(float(np.clip((np.trace(a.T @ b) - 1.0) / 2.0, -1.0, 1.0)))


def fuse(weighted):
    """Average pose estimates by weight, without those that contradict the best marker."""
    _, best = max(weighted, key=lambda item: item[0])
    kept = [(weight, pose) for weight, pose in weighted
            if np.linalg.norm(pose[:3, 3] - best[:3, 3]) <= AGREEMENT[0] and
            rotation_angle(pose[:3, :3], best[:3, :3]) <= AGREEMENT[1]]
    total = sum(weight for weight, _ in kept)
    result = np.eye(4)
    result[:3, 3] = sum(weight * pose[:3, 3] for weight, pose in kept) / total
    # The rotation closest to the weighted mean of nearby rotation matrices.
    u, _, vt = np.linalg.svd(sum(weight * pose[:3, :3] for weight, pose in kept))
    result[:3, :3] = u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt
    return result
