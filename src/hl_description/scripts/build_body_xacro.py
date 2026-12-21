#!/usr/bin/env python3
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
Generate urdf/g1_body.xacro from the vendored Unitree G1 URDF.

The vendored URDF stays unmodified (provenance); every change is made here, deterministically:

* mesh URIs become package://hl_description/third_party/unitree_g1/meshes/...
* each mesh collision becomes one box: the smaller of the PCA-oriented and the axis-aligned
  bounding box of the mesh. Mesh-mesh contact is slow in DART and unnecessary for the MVP.
  Sphere and cylinder collisions are kept; the decorative logo has no collision.
* palm pads: the source rubber hands have no collision at all; a box around each hand mesh is
  added so the two-handed squeeze grasp (P1) has contact geometry.
* armature: SDF has no joint armature, so each joint's rotor inertia (config/joint_actuators.yaml)
  is added to its child link as a rotor disk, selected by the xacro parameter `armature`.

Usage:
    build_body_xacro.py            write urdf/g1_body.xacro
    build_body_xacro.py --check    exit 1 if urdf/g1_body.xacro is out of date
"""

import argparse
import pathlib
import sys
import xml.etree.ElementTree as ET

# Run from the source tree: use its hl_description package, not an installed copy.
PACKAGE_DIR = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PACKAGE_DIR))

from hl_description.urdf_model import (  # noqa: E402
    add_rotor_inertia, matrix_to_rpy, rpy_to_matrix)
import numpy as np  # noqa: E402
import yaml  # noqa: E402

VENDOR_DIR = PACKAGE_DIR / 'third_party' / 'unitree_g1'
SOURCE_URDF = VENDOR_DIR / 'g1_29dof_rev_1_0.urdf'
ACTUATORS = PACKAGE_DIR / 'config' / 'joint_actuators.yaml'
OUTPUT = PACKAGE_DIR / 'urdf' / 'g1_body.xacro'
MESH_URI = 'package://hl_description/third_party/unitree_g1/meshes/'
XACRO_NS = 'http://www.ros.org/wiki/xacro'
NO_COLLISION = {'logo_link'}
PALM_PAD_LINKS = ('left_rubber_hand', 'right_rubber_hand')


def fmt(value):
    """Format a float deterministically and compactly."""
    text = f'{value:.6g}'
    return '0' if text in ('-0', '0') else text


def vec(values):
    return ' '.join(fmt(v) for v in values)


def read_stl(path):
    """Return the unique vertices of a binary or ASCII STL file."""
    data = path.read_bytes()
    if len(data) >= 84:
        count = int.from_bytes(data[80:84], 'little')
        if 84 + 50 * count == len(data):
            records = np.frombuffer(
                data, offset=84, count=count,
                dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
            return np.unique(records['v'].reshape(-1, 3).astype(float), axis=0)
    vertices = [
        [float(x) for x in line.split()[1:4]]
        for line in data.decode('ascii', 'replace').splitlines()
        if line.strip().startswith('vertex')]
    return np.unique(np.array(vertices), axis=0)


def bounding_box(points):
    """Return (center, rotation, size) of the smaller of the PCA and axis-aligned boxes."""
    candidates = []
    lo, hi = points.min(axis=0), points.max(axis=0)
    candidates.append(((lo + hi) / 2, np.eye(3), hi - lo))
    centered = points - points.mean(axis=0)
    _, vecs = np.linalg.eigh(centered.T @ centered)
    rot = vecs[:, ::-1]
    if np.linalg.det(rot) < 0:
        rot[:, 2] = -rot[:, 2]
    local = points @ rot
    lo, hi = local.min(axis=0), local.max(axis=0)
    candidates.append((rot @ ((lo + hi) / 2), rot, hi - lo))
    return min(candidates, key=lambda c: float(np.prod(c[2])))


def origin_matrix(elem):
    o = elem.find('origin')
    xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
    rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
    t = np.eye(4)
    t[:3, :3] = rpy_to_matrix(rpy)
    t[:3, 3] = xyz
    return t


def mesh_points_in_link(elem):
    mesh = elem.find('geometry/mesh')
    name = mesh.get('filename').split('meshes/', 1)[-1]
    points = read_stl(VENDOR_DIR / 'meshes' / name)
    if mesh.get('scale'):
        points = points * np.array([float(s) for s in mesh.get('scale').split()])
    t = origin_matrix(elem)
    return points @ t[:3, :3].T + t[:3, 3]


def box_collision(name, points):
    center, rot, size = bounding_box(points)
    col = ET.Element('collision', name=name)
    ET.SubElement(col, 'origin', xyz=vec(center), rpy=vec(matrix_to_rpy(rot)))
    geom = ET.SubElement(col, 'geometry')
    ET.SubElement(geom, 'box', size=vec(size))
    return col


def inertia_matrix(elem):
    i = elem.find('inertia')
    g = {k: float(i.get(k, 0)) for k in ('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz')}
    return np.array([[g['ixx'], g['ixy'], g['ixz']],
                     [g['ixy'], g['iyy'], g['iyz']],
                     [g['ixz'], g['iyz'], g['izz']]])


def set_inertia(elem, mat):
    i = elem.find('inertia')
    for key, (r, c) in {'ixx': (0, 0), 'ixy': (0, 1), 'ixz': (0, 2),
                        'iyy': (1, 1), 'iyz': (1, 2), 'izz': (2, 2)}.items():
        i.set(key, fmt(mat[r, c]))


def build(source=SOURCE_URDF, actuators=ACTUATORS):
    root = ET.parse(source).getroot()
    armature = {name: cfg['armature'] for name, cfg in
                yaml.safe_load(actuators.read_text())['joints'].items()}
    # child link -> (joint axis in the child frame, armature)
    rotor = {}
    for joint in root.findall('joint'):
        if joint.get('type') in ('revolute', 'continuous'):
            name = joint.get('name')
            if name not in armature:
                raise SystemExit(f'{name} has no entry in {actuators.name}')
            axis = [float(v) for v in joint.find('axis').get('xyz').split()]
            rotor[joint.find('child').get('link')] = (np.array(axis), armature[name])

    ET.register_namespace('xacro', XACRO_NS)
    robot = ET.Element('robot')
    macro = ET.SubElement(
        robot, f'{{{XACRO_NS}}}macro', name='g1_body',
        params='armature:=true foot_contact_radius:=0.005')

    for material in root.findall('material'):
        macro.append(material)

    for link in root.findall('link'):
        name = link.get('name')
        out = ET.SubElement(macro, 'link', name=name)
        inertial = link.find('inertial')
        if inertial is not None and name in rotor:
            axis, arm = rotor[name]
            rot = origin_matrix(inertial)[:3, :3]
            with_rotor = ET.fromstring(ET.tostring(inertial))
            set_inertia(with_rotor, add_rotor_inertia(inertia_matrix(inertial), rot.T @ axis, arm))
            ET.SubElement(out, f'{{{XACRO_NS}}}if', value='${armature}').append(with_rotor)
            ET.SubElement(out, f'{{{XACRO_NS}}}unless', value='${armature}').append(inertial)
        elif inertial is not None:
            out.append(inertial)
        for visual in link.findall('visual'):
            mesh = visual.find('geometry/mesh')
            if mesh is not None:
                mesh.set('filename', MESH_URI + mesh.get('filename').split('meshes/', 1)[-1])
            out.append(visual)
        if name in NO_COLLISION:
            continue
        for index, col in enumerate(link.findall('collision')):
            col_name = f'{name}_collision' + (f'_{index}' if index else '')
            if col.find('geometry/mesh') is not None:
                out.append(box_collision(col_name, mesh_points_in_link(col)))
            else:
                col.set('name', col_name)
                if name.endswith('ankle_roll_link') and col.find('geometry/sphere') is not None:
                    col.find('geometry/sphere').set('radius', '${foot_contact_radius}')
                out.append(col)
        if name in PALM_PAD_LINKS:
            visual = link.find('visual')
            out.append(box_collision(name.replace('rubber_hand', 'palm_pad'),
                                     mesh_points_in_link(visual)))

    for joint in root.findall('joint'):
        macro.append(joint)

    ET.indent(robot, space='  ')
    body = ET.tostring(robot, encoding='unicode')
    header = (
        '<?xml version="1.0"?>\n'
        '<!--\n'
        '  GENERATED FILE - do not edit. Regenerate with src/hl_description/scripts/'
        'build_body_xacro.py\n'
        '  Source: third_party/unitree_g1/g1_29dof_rev_1_0.urdf (unitree_ros, BSD-3-Clause;\n'
        '  commit in third_party/unitree_g1/SOURCE.md). Changes: package:// mesh URIs, box\n'
        '  collisions instead of meshes, palm pads on both rubber hands, optional rotor armature\n'
        '  (xacro param armature, values from config/joint_actuators.yaml).\n'
        '-->\n')
    return header + body + '\n'


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    content = build()
    if args.check:
        current = OUTPUT.read_text() if OUTPUT.exists() else ''
        if current != content:
            sys.exit(f'{OUTPUT} is out of date; run {pathlib.Path(__file__).name}')
        print(f'{OUTPUT.name} is up to date')
        return
    OUTPUT.write_text(content)
    print(f'wrote {OUTPUT}')


if __name__ == '__main__':
    main()
