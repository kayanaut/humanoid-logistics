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
Distances between the pinned G1 and the static boxes of a cell world.

The robot's collision shapes are primitives in the URDF, so coal computes exact distances
without meshes. Cell geometry comes from the rendered world SDF: every box collision of a static
model becomes one obstacle. Poses are world poses; the pelvis sits at (0, 0, pelvis_height).
"""

from dataclasses import dataclass
import xml.etree.ElementTree as ET

import coal
import numpy as np
import pinocchio as pin


@dataclass
class Obstacle:
    name: str
    size: np.ndarray
    pose: pin.SE3


def _pose(element):
    node = element.find('pose')
    values = [0.0] * 6 if node is None else [float(v) for v in node.text.split()]
    return pin.SE3(pin.rpy.rpyToMatrix(*values[3:]), np.array(values[:3]))


def static_boxes(sdf_text):
    """Return every box collision of the static models in a world SDF as an Obstacle."""
    world = ET.fromstring(sdf_text).find('world')
    obstacles = []
    for model in world.findall('model'):
        if (model.findtext('static') or '').strip() != 'true':
            continue
        model_pose = _pose(model)
        for link in model.findall('link'):
            link_pose = model_pose * _pose(link)
            for collision in link.findall('collision'):
                box = collision.find('geometry/box')
                if box is None:
                    continue
                size = np.array([float(v) for v in box.findtext('size').split()])
                name = f"{model.get('name')}/{collision.get('name')}"
                obstacles.append(Obstacle(name, size, link_pose * _pose(collision)))
    return obstacles


class RobotCollision:
    """Collision model of the whole robot with the pelvis fixed in the world."""

    def __init__(self, urdf_xml, pelvis_height):
        self.model = pin.buildModelFromXML(urdf_xml)
        self.geometry = pin.buildGeomFromUrdfString(
            self.model, urdf_xml, pin.GeometryType.COLLISION)
        self.data = self.model.createData()
        self.geometry_data = self.geometry.createData()
        self.base = pin.SE3(np.eye(3), np.array([0.0, 0.0, pelvis_height]))

    def configuration(self, positions):
        q = pin.neutral(self.model)
        for name, value in positions.items():
            q[self.model.joints[self.model.getJointId(name)].idx_q] = value
        return q

    def distances(self, positions, obstacles, links=None):
        """
        Sorted (distance [m], robot geometry, obstacle) for every pair.

        `links` restricts the robot side to geometries whose name contains one of the strings.
        A negative distance is a penetration depth.
        """
        pin.updateGeometryPlacements(self.model, self.data, self.geometry, self.geometry_data,
                                     self.configuration(positions))
        request = coal.DistanceRequest()
        shapes = [(o, coal.Box(*o.size), _transform(o.pose)) for o in obstacles]
        pairs = []
        for i, item in enumerate(self.geometry.geometryObjects):
            if links is not None and not any(s in item.name for s in links):
                continue
            placement = _transform(self.base * self.geometry_data.oMg[i])
            for obstacle, shape, transform in shapes:
                result = coal.DistanceResult()
                distance = coal.distance(item.geometry, placement, shape, transform,
                                         request, result)
                pairs.append((float(distance), item.name, obstacle.name))
        return sorted(pairs)

    def self_distances(self, positions, links, others):
        """Sorted (distance [m], geometry, geometry) between two groups of robot geometries."""
        pin.updateGeometryPlacements(self.model, self.data, self.geometry, self.geometry_data,
                                     self.configuration(positions))
        request = coal.DistanceRequest()
        objects = self.geometry.geometryObjects
        placements = [_transform(m) for m in self.geometry_data.oMg]

        def group(keys):
            return [i for i, o in enumerate(objects) if any(k in o.name for k in keys)]

        pairs = []
        for i in group(links):
            for j in group(others):
                result = coal.DistanceResult()
                distance = coal.distance(objects[i].geometry, placements[i],
                                         objects[j].geometry, placements[j], request, result)
                pairs.append((float(distance), objects[i].name, objects[j].name))
        return sorted(pairs)

    def self_collision_distances(self, positions, disabled_pairs=()):
        """Sorted distances for distinct links, honoring the SRDF collision exclusions."""
        pin.updateGeometryPlacements(self.model, self.data, self.geometry, self.geometry_data,
                                     self.configuration(positions))
        request = coal.DistanceRequest()
        objects = self.geometry.geometryObjects
        placements = [_transform(m) for m in self.geometry_data.oMg]
        disabled = {frozenset(pair) for pair in disabled_pairs}
        pairs = []
        for i, first in enumerate(objects):
            first_link = self.model.frames[first.parentFrame].name
            for j in range(i + 1, len(objects)):
                second = objects[j]
                second_link = self.model.frames[second.parentFrame].name
                if first_link == second_link or frozenset((first_link, second_link)) in disabled:
                    continue
                result = coal.DistanceResult()
                distance = coal.distance(first.geometry, placements[i], second.geometry,
                                         placements[j], request, result)
                pairs.append((float(distance), first_link, second_link))
        return sorted(pairs)


def _transform(se3):
    return coal.Transform3s(se3.rotation, se3.translation)
