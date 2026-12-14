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
Regenerate the disabled-collision matrix of config/g1.srdf (issue #3).

MoveIt's collisions_updater samples the pinned G1 URDF and disables adjacent links, pairs
that collide in the default state, pairs that always collide, and pairs that never collide in
the sampled trials. MANUAL then adds the few overlapping neighbours that collide in most samples
without being adjacent; each carries its measured overlap. The SRDF records the URDF geometry
hash, so test_srdf.py fails when the URDF changes and the matrix is stale.

Run in the dev container after building hl_description:
    python3 src/hl_moveit_config/scripts/collision_matrix.py [--trials 10000]
"""

import argparse
import hashlib
import pathlib
import re
import subprocess
import tempfile
import xml.etree.ElementTree as ET

SRDF = pathlib.Path(__file__).resolve().parents[1] / 'config' / 'g1.srdf'
BEGIN = '<!-- BEGIN generated collision matrix -->'
END = '<!-- END generated collision matrix -->'
HASH = re.compile(r'urdf_geometry_sha256=([0-9a-f]{64})')

# Neighbours two joints apart whose simplified collision meshes overlap in most configurations
# (fraction of 5000 uniform samples within the joint limits, pinocchio and coal, 2026-12-14).
# collisions_updater keeps them enabled because they are neither adjacent nor always in contact;
# MoveIt would then reject most arm states. The arm links beyond them stay checked.
MANUAL = [
    ('left_wrist_roll_link', 'left_wrist_yaw_link', 0.965),
    ('right_wrist_roll_link', 'right_wrist_yaw_link', 0.967),
    ('left_elbow_link', 'left_wrist_pitch_link', 0.415),
    ('right_elbow_link', 'right_wrist_pitch_link', 0.413),
    ('left_shoulder_roll_link', 'torso_link', 0.454),
    ('right_shoulder_roll_link', 'torso_link', 0.461),
]


def robot_urdf():
    """Return the URDF move_group loads: the pinned variant without the simulation tags."""
    import xacro
    from ament_index_python.packages import get_package_share_directory
    path = pathlib.Path(get_package_share_directory('hl_description')) / 'urdf' / 'g1.urdf.xacro'
    return xacro.process_file(str(path), mappings={'variant': 'pinned', 'sim': 'false'}).toxml()


def geometry_hash(urdf_xml):
    """Hash what decides self-collision: joints (kinematics, limits) and collision elements."""
    root = ET.fromstring(urdf_xml)
    parts = []
    for joint in root.iter('joint'):
        children = [ET.tostring(child, encoding='unicode') for child in joint
                    if child.tag in ('parent', 'child', 'origin', 'axis', 'limit')]
        parts.append(f'joint {joint.get("name")} {joint.get("type")} {"".join(children)}')
    for link in root.iter('link'):
        collisions = [ET.tostring(c, encoding='unicode') for c in link.findall('collision')]
        parts.append(f'link {link.get("name")} {"".join(collisions)}')
    text = '\n'.join(sorted(' '.join(p.split()) for p in parts))
    return hashlib.sha256(text.encode()).hexdigest()


def disabled_pairs(srdf_text):
    """Return {frozenset(link1, link2): reason} of every disable_collisions entry."""
    root = ET.fromstring(srdf_text)
    return {frozenset((e.get('link1'), e.get('link2'))): e.get('reason')
            for e in root.iter('disable_collisions')}


def recorded_hash(srdf_text):
    match = HASH.search(srdf_text)
    return match.group(1) if match else None


def strip_matrix(srdf_text):
    """Return the SRDF without its collision matrix."""
    if BEGIN in srdf_text:
        start = srdf_text.index(BEGIN)
        end = srdf_text.index(END) + len(END)
        srdf_text = srdf_text[:start].rstrip() + '\n' + srdf_text[end:].lstrip('\n')
    srdf_text = re.sub(r'\n\s*<!--[^>]*-->(?=\s*<disable_collisions)', '', srdf_text)
    return re.sub(r'\n\s*<disable_collisions[^>]*/>', '', srdf_text)


def generate(trials):
    urdf = robot_urdf()
    base = strip_matrix(SRDF.read_text())
    with tempfile.TemporaryDirectory() as tmp:
        tmp = pathlib.Path(tmp)
        (tmp / 'g1.urdf').write_text(urdf)
        (tmp / 'base.srdf').write_text(base)
        subprocess.run(['ros2', 'run', 'moveit_setup_assistant', 'collisions_updater',
                        '--urdf', str(tmp / 'g1.urdf'), '--srdf', str(tmp / 'base.srdf'),
                        '--output', str(tmp / 'out.srdf'), '--default', '--always',
                        '--trials', str(trials)], check=True, capture_output=True)
        generated = ET.fromstring((tmp / 'out.srdf').read_text())
    lines = [f'  {BEGIN}',
             f'  <!-- collisions_updater with default and always pairs, {trials} trials; '
             f'urdf_geometry_sha256={geometry_hash(urdf)} -->']
    seen = set()
    for entry in generated.iter('disable_collisions'):
        pair = frozenset((entry.get('link1'), entry.get('link2')))
        seen.add(pair)
        lines.append(f'  <disable_collisions link1="{entry.get("link1")}" '
                     f'link2="{entry.get("link2")}" reason="{entry.get("reason")}"/>')
    lines.append('  <!-- Manual: overlapping neighbours, see MANUAL in collision_matrix.py -->')
    for first, second, fraction in MANUAL:
        if frozenset((first, second)) not in seen:
            lines.append(f'  <disable_collisions link1="{first}" link2="{second}" '
                         f'reason="User"/>  <!-- overlap in {fraction:.0%} of samples -->')
    lines.append(f'  {END}')
    closing = base.rindex('</robot>')
    SRDF.write_text(base[:closing].rstrip() + '\n\n' + '\n'.join(lines) + '\n</robot>\n')
    print(f'{SRDF}: {len(lines) - 4} disabled pairs')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--trials', type=int, default=10000)
    generate(parser.parse_args().trials)
