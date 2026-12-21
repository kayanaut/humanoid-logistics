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
Tests of the box pose from its markers, on images drawn through a pinhole camera.

The tests cover the chain from the marker layout (hl_gazebo.scenario) to the fused pose. They
cannot show how Gazebo turns a texture on its panel: /hl/perception/pose_error measures that.
"""

import math

import cv2
from hl_gazebo import scenario
from hl_perception import markers
import numpy as np
import pytest

SIZE = [0.20, 0.30, 0.20]
LAYOUT = {face: index for index, face in enumerate(
    ('top', 'x_plus', 'x_minus', 'y_plus', 'y_minus'))}
DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
MARKER = 0.10
CAMERA = np.array([[465.6, 0.0, 320.0], [0.0, 465.6, 240.0], [0.0, 0.0, 1.0]])
PITCH = math.radians(47.6)  # of the head camera below the horizon
HEIGHT = 1.263              # m, of the head camera


def turn(angle):
    cos, sin = math.cos(angle), math.sin(angle)
    return np.array([[cos, -sin, 0.0], [sin, cos, 0.0], [0.0, 0.0, 1.0]])


def box_in_camera(distance, top, yaw=0.0, side=0.0):
    """Return the pose of a box whose centre is `distance` ahead of the camera."""
    down, ahead = math.sin(PITCH), math.cos(PITCH)
    # Columns: the axes of the optical frame (right, down, forward) in a level frame.
    camera = np.column_stack(([0.0, -1.0, 0.0], [-down, 0.0, -ahead], [ahead, 0.0, -down]))
    pose = np.eye(4)
    pose[:3, :3] = camera.T @ turn(yaw)
    pose[:3, 3] = camera.T @ np.array([distance, side, top - SIZE[2] / 2.0 - HEIGHT])
    return pose


def draw(box):
    """Draw the markers of the faces that the camera sees."""
    image = np.full((480, 640), 120, np.uint8)
    for face, number in LAYOUT.items():
        pose = box @ markers.marker_in_box(face, SIZE)
        if pose[:3, 2] @ pose[:3, 3] >= 0.0:  # the face looks away from the camera
            continue
        side = MARKER * 8.0 / 6.0  # with the white quiet zone
        half = side / 2.0
        corners = half * np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]])
        points = (pose[:3, :3] @ corners.T).T + pose[:3, 3]
        pixels = (CAMERA @ points.T).T
        pixels = (pixels[:, :2] / pixels[:, 2:]).astype(np.float32)
        texture = np.full((160, 160), 255, np.uint8)
        texture[20:140, 20:140] = cv2.aruco.drawMarker(DICTIONARY, number, 120)
        source = np.array([[0, 0], [160, 0], [160, 160], [0, 160]], np.float32)
        warp = cv2.getPerspectiveTransform(source, pixels)
        drawn = cv2.warpPerspective(texture, warp, (640, 480), flags=cv2.INTER_AREA)
        mask = cv2.warpPerspective(np.full_like(texture, 255), warp, (640, 480))
        image[mask > 127] = drawn[mask > 127]
    return cv2.GaussianBlur(image, (3, 3), 0)


def locate(box):
    found = markers.estimates(draw(box), DICTIONARY, MARKER, CAMERA, np.zeros(5), None, LAYOUT,
                              SIZE)
    return found, markers.fuse(found) if found else None


def test_panels_point_out_of_the_box():
    for face, (_, _, normal) in scenario.FACE_AXES.items():
        pose = markers.marker_in_box(face, SIZE)
        assert pose[:3, 2] == pytest.approx(normal)
        assert np.linalg.det(pose[:3, :3]) == pytest.approx(1.0)


@pytest.mark.parametrize('distance,top,count', [
    (0.25, 0.95, 1),    # parked: the top marker
    (0.60, 0.95, 2),    # on the way: the top and the front marker
    (0.76, 0.95, 1),    # in front of the table: the front marker alone
    (0.62, 1.05, 1)])   # after a retreat from the highest truck deck
@pytest.mark.parametrize('yaw', [-0.2, 0.0, 0.2])
def test_the_box_is_found_where_the_mission_looks_for_it(distance, top, count, yaw):
    box = box_in_camera(distance, top, yaw)
    found, pose = locate(box)
    assert len(found) >= count
    assert np.linalg.norm(pose[:3, 3] - box[:3, 3]) < 0.015
    assert markers.rotation_angle(pose[:3, :3], box[:3, :3]) < math.radians(4.0)


def test_fusion_ignores_an_estimate_that_contradicts_the_best_marker():
    good, wrong = np.eye(4), np.eye(4)
    wrong[:3, :3] = turn(0.6)
    wrong[:3, 3] = [0.1, 0.0, 0.0]
    assert markers.fuse([(100.0, wrong), (900.0, good)]) == pytest.approx(good)


def test_fusion_weights_by_image_area():
    near, far = np.eye(4), np.eye(4)
    far[:3, 3] = [0.01, 0.0, 0.0]
    assert markers.fuse([(900.0, near), (100.0, far)])[0, 3] == pytest.approx(0.001)


def test_depth_gives_the_point_behind_a_pixel():
    depth = np.full((480, 640), 0.8, np.float32)
    assert markers.depth_point(depth, (320.0, 240.0), CAMERA) == pytest.approx((0.0, 0.0, 0.8))
    assert markers.depth_point(depth, (1.0, 240.0), CAMERA) is None
    depth[:] = np.nan
    assert markers.depth_point(depth, (320.0, 240.0), CAMERA) is None
