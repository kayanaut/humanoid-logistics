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
Vendor the Unitree G1 29-DoF description from unitree_ros at a pinned commit.

Only the files this project uses are copied: the rev 1.0 URDF, its MJCF twin (reference for
rotor armature values), the meshes the URDF references and the BSD-3 license. A SHA-256 manifest
makes the copy verifiable:

    fetch_g1_assets.py                 download into third_party/unitree_g1 (must be empty)
    fetch_g1_assets.py --verify        check the vendored files against MANIFEST.sha256
"""

import argparse
import hashlib
import pathlib
import sys
import urllib.request
import xml.etree.ElementTree as ET

UPSTREAM_REPO = 'unitreerobotics/unitree_ros'
PINNED_SHA = 'de7f712acbe0b9dde77ca4e1c35183396c2a9b82'
UPSTREAM_DIR = 'robots/g1_description'
URDF_NAME = 'g1_29dof_rev_1_0.urdf'
MJCF_NAME = 'g1_29dof_rev_1_0.xml'

PACKAGE_DIR = pathlib.Path(__file__).resolve().parent.parent
DEFAULT_DEST = PACKAGE_DIR / 'third_party' / 'unitree_g1'


def raw_url(sha, path):
    return f'https://raw.githubusercontent.com/{UPSTREAM_REPO}/{sha}/{path}'


def download(url):
    with urllib.request.urlopen(url, timeout=60) as response:
        return response.read()


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def referenced_meshes(urdf_bytes):
    root = ET.fromstring(urdf_bytes)
    names = set()
    for mesh in root.iter('mesh'):
        filename = mesh.get('filename', '')
        if filename:
            names.add(filename.split('meshes/', 1)[-1])
    return sorted(names)


def fetch(dest, sha):
    if dest.exists() and any(dest.iterdir()):
        sys.exit(f'{dest} is not empty; remove it first to re-vendor')
    dest.mkdir(parents=True, exist_ok=True)
    (dest / 'meshes').mkdir()

    files = {}
    urdf = download(raw_url(sha, f'{UPSTREAM_DIR}/{URDF_NAME}'))
    files[URDF_NAME] = urdf
    files[MJCF_NAME] = download(raw_url(sha, f'{UPSTREAM_DIR}/{MJCF_NAME}'))
    files['LICENSE'] = download(raw_url(sha, 'LICENSE'))
    for mesh in referenced_meshes(urdf):
        files[f'meshes/{mesh}'] = download(raw_url(sha, f'{UPSTREAM_DIR}/meshes/{mesh}'))

    manifest = []
    for rel, data in sorted(files.items()):
        (dest / rel).write_bytes(data)
        manifest.append(f'{sha256(data)}  {rel}')
    (dest / 'MANIFEST.sha256').write_text('\n'.join(manifest) + '\n')
    (dest / 'SOURCE.md').write_text(
        '# Vendored Unitree G1 description\n\n'
        f'- Upstream: https://github.com/{UPSTREAM_REPO}/tree/{sha}/{UPSTREAM_DIR}\n'
        f'- Commit: `{sha}`\n'
        '- License: BSD-3-Clause (see `LICENSE`, copied unchanged from the upstream repository)\n'
        f'- Files: `{URDF_NAME}`, `{MJCF_NAME}` and the {len(files) - 3} meshes the URDF '
        'references.\n'
        '  They are unmodified. `MANIFEST.sha256` lists their checksums.\n'
        '- Regenerate: `src/hl_description/scripts/fetch_g1_assets.py` (empty this directory '
        'first).\n'
        '- Our changes (collision primitives, sensors, ros2_control, armature) live in\n'
        '  `urdf/g1_body.xacro`, produced by `scripts/build_body_xacro.py`.\n')
    print(f'vendored {len(files)} files from {UPSTREAM_REPO}@{sha[:12]} into {dest}')


def verify(dest):
    manifest = dest / 'MANIFEST.sha256'
    if not manifest.exists():
        sys.exit(f'missing {manifest}')
    bad = []
    count = 0
    for line in manifest.read_text().splitlines():
        digest, rel = line.split('  ', 1)
        count += 1
        path = dest / rel
        if not path.exists() or sha256(path.read_bytes()) != digest:
            bad.append(rel)
    if bad:
        sys.exit('checksum mismatch or missing: ' + ', '.join(bad))
    print(f'{count} vendored files verified')


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--dest', type=pathlib.Path, default=DEFAULT_DEST)
    parser.add_argument('--sha', default=PINNED_SHA)
    parser.add_argument('--verify', action='store_true')
    args = parser.parse_args()
    if args.verify:
        verify(args.dest)
    else:
        fetch(args.dest, args.sha)


if __name__ == '__main__':
    main()
