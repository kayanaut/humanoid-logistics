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
Fail CI when the documentation drifts from the repository.

Five checks, standard library only:
1. Every relative link and heading anchor in a Markdown file resolves, and no link points
   into a host-only folder (build/, install/, log/, data/).
2. Every image or video under docs/ is referenced by some Markdown file.
3. Every dated **Status:** line is at most 30 days older than the newest gate report
   (a warning, not a failure).
4. Every git tag has a release note in docs/releases/, and SECURITY.md does not say
   that no releases exist.
5. Every dependency in a src/*/package.xml has a row in docs/dependency_register.md.

Usage: python3 scripts/ci/check_docs.py   (from any folder; exit code 1 on failure)
"""

import datetime
import os
import pathlib
import re
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
HOST_ONLY = ('build', 'install', 'log', 'data')
SKIP_DIRS = set(HOST_ONLY) | {'.git', 'node_modules', '__pycache__', '.pytest_cache'}
MEDIA = {'.png', '.jpg', '.jpeg', '.gif', '.svg', '.webp', '.mp4', '.webm'}
STATUS_MAX_AGE_DAYS = 30

# Media that wait for a keep-or-delete decision. Empty this set once it is made.
MEDIA_PENDING_REVIEW = {
    'docs/initial_system_architecture.png',
    'docs/screenshots/P0_foxglove_07.12.png',
    'docs/media/p3/walking_layout_seed_400v2.png',
    'docs/media/p1/seed-49-preview.jpg',
}

# Build tools of ROS 2 itself; the register does not list them one by one.
BUILD_TOOL_PREFIXES = ('ament_', 'rosidl_')

# Packages that a group row of the register covers, mapped to that row's key.
COVERED_BY = {
    'action_msgs': 'common_interfaces',
    'composition_interfaces': 'common_interfaces',
    'diagnostic_msgs': 'common_interfaces',
    'geometry_msgs': 'common_interfaces',
    'lifecycle_msgs': 'common_interfaces',
    'nav_msgs': 'common_interfaces',
    'rcl_interfaces': 'common_interfaces',
    'sensor_msgs': 'common_interfaces',
    'sensor_msgs_py': 'common_interfaces',
    'shape_msgs': 'common_interfaces',
    'std_msgs': 'common_interfaces',
    'std_srvs': 'common_interfaces',
    'tf2_msgs': 'common_interfaces',
    'trajectory_msgs': 'common_interfaces',
    'controller_interface': 'ros2_control',
    'controller_manager_msgs': 'ros2_control',
    'hardware_interface': 'ros2_control',
    'forward_command_controller': 'ros2_controllers',
    'imu_sensor_broadcaster': 'ros2_controllers',
    'joint_state_broadcaster': 'ros2_controllers',
    'joint_trajectory_controller': 'ros2_controllers',
    'moveit_configs_utils': 'moveit',
    'moveit_msgs': 'moveit',
    'moveit_ros_move_group': 'moveit',
    'moveit_setup_assistant': 'moveit',
    'moveit_simple_controller_manager': 'moveit',
    'pilz_industrial_motion_planner': 'moveit',
    'rclcpp_action': 'rclcpp',
    'rclcpp_components': 'rclcpp',
    'ros2bag': 'rosbag2',
    'rosbag2_py': 'rosbag2',
    'ros_gz_bridge': 'ros_gz',
    'ros_gz_interfaces': 'ros_gz',
    'ros_gz_sim': 'ros_gz',
}

LINK = re.compile(r'!?\[[^\]]*\]\(\s*<?([^)\s>]+)>?(?:\s+"[^"]*")?\s*\)|(?:src|href)="([^"]+)"')
HEADING = re.compile(r'^(#{1,6})\s+(.*?)\s*#*\s*$', re.M)
FENCE = re.compile(r'^(```|~~~).*?^\1\s*$', re.M | re.S)
INLINE_CODE = re.compile(r'`[^`\n]*`')
DATE = re.compile(r'\b(20\d\d-\d\d-\d\d)\b')


def git(*args):
    """Return the output of a git command in the repository, or None if git fails."""
    try:
        result = subprocess.run(
            ['git', '-c', f'safe.directory={ROOT}', *args], cwd=ROOT,
            capture_output=True, text=True, check=True)
    except (OSError, subprocess.CalledProcessError):
        return None
    return result.stdout


def repo_files():
    """List tracked and untracked, not ignored files, relative to the root."""
    listing = git('ls-files', '--cached', '--others', '--exclude-standard')
    if listing is not None:
        return sorted({line for line in listing.splitlines()
                       if line and (ROOT / line).exists()
                       and line.split('/')[0] not in SKIP_DIRS})
    files = []
    for folder, dirs, names in os.walk(ROOT):
        dirs[:] = [d for d in dirs if d not in SKIP_DIRS]
        for name in names:
            files.append(str((pathlib.Path(folder) / name).relative_to(ROOT)))
    return sorted(files)


def slug(text):
    """Turn a heading into its GitHub anchor."""
    text = re.sub(r'!?\[([^\]]*)\]\([^)]*\)', r'\1', text)
    text = re.sub(r'<[^>]+>', '', text).strip().lower()
    text = re.sub(r'[^\w\- ]', '', text)
    return text.replace(' ', '-')


def anchors(path, cache={}):
    """Return the set of heading anchors of a Markdown file, with GitHub's -1, -2 suffixes."""
    if path not in cache:
        seen = {}
        result = set()
        body = FENCE.sub('', path.read_text(encoding='utf-8'))
        for _, title in HEADING.findall(body):
            base = slug(title)
            count = seen.get(base, 0)
            result.add(base if count == 0 else f'{base}-{count}')
            seen[base] = count + 1
        body_ids = re.findall(r'<a\s+(?:name|id)="([^"]+)"', body)
        cache[path] = result | set(body_ids)
    return cache[path]


def links(text):
    """Yield every link target outside code blocks and inline code."""
    text = INLINE_CODE.sub('', FENCE.sub('', text))
    for match in LINK.finditer(text):
        yield match.group(1) or match.group(2)


def check_links(markdown):
    """Check relative links and anchors; return errors and the set of referenced files."""
    errors, referenced = [], set()
    for name in markdown:
        source = ROOT / name
        for url in links(source.read_text(encoding='utf-8')):
            if re.match(r'^[a-z][a-z0-9+.-]*:', url, re.I) or url.startswith('//'):
                continue
            path, _, anchor = url.partition('#')
            target = (source.parent / path).resolve() if path else source
            try:
                relative = target.relative_to(ROOT)
            except ValueError:
                errors.append(f'{name}: link leaves the repository: {url}')
                continue
            if relative.parts and relative.parts[0] in HOST_ONLY:
                errors.append(f'{name}: link into host-only folder {relative.parts[0]}/: {url}')
                continue
            if not target.exists():
                errors.append(f'{name}: missing target: {url}')
                continue
            referenced.add(str(relative))
            if anchor and target.suffix == '.md' and anchor not in anchors(target):
                errors.append(f'{name}: missing anchor: {url}')
    return errors, referenced


def check_media(files, markdown, referenced):
    """Report media under docs/ that no Markdown file links to or names by path."""
    # Release notes link media by tag-pinned GitHub URLs or name them in code spans.
    text = '\n'.join((ROOT / name).read_text(encoding='utf-8') for name in markdown)
    errors = []
    for name in files:
        if (name.startswith('docs/') and pathlib.Path(name).suffix.lower() in MEDIA
                and name not in referenced and name not in text
                and name not in MEDIA_PENDING_REVIEW):
            errors.append(f'{name}: no Markdown file references this media file')
    return errors


def check_status_dates(markdown):
    """Warn about dated Status lines that are much older than the newest gate report."""
    gate_dates = []
    for report in sorted((ROOT / 'docs/gates').glob('G*_report.md')):
        gate_dates += DATE.findall(report.read_text(encoding='utf-8'))
    if not gate_dates:
        return []
    newest = datetime.date.fromisoformat(max(gate_dates))
    warnings = []
    for name in markdown:
        if name.startswith('docs/archive/'):
            continue
        for line in (ROOT / name).read_text(encoding='utf-8').splitlines():
            if '**Status:**' not in line:
                continue
            dates = DATE.findall(line)
            if not dates:
                continue
            age = (newest - datetime.date.fromisoformat(max(dates))).days
            if age > STATUS_MAX_AGE_DAYS:
                warnings.append(f'{name}: Status line is {age} days older than the newest '
                                f'gate report ({newest})')
    return warnings


def check_releases():
    """Require a release note for every tag, and no 'no releases' claim in SECURITY.md."""
    errors = []
    tags = git('tag', '--list')
    if tags is None:
        print('note: git is unavailable, so the tag check was skipped')
    else:
        for tag in tags.split():
            if not (ROOT / 'docs/releases' / f'{tag}.md').exists():
                errors.append(f'docs/releases/{tag}.md: tag {tag} has no release note')
    security = ROOT / 'SECURITY.md'
    if security.exists() and re.search(r'no releases', security.read_text(encoding='utf-8'),
                                       re.I):
        errors.append('SECURITY.md: still says the project has no releases')
    return errors


def check_dependencies():
    """Require a register row for every package.xml dependency outside the project."""
    register = (ROOT / 'docs/dependency_register.md').read_text(encoding='utf-8')
    errors = []
    for manifest in sorted((ROOT / 'src').glob('*/package.xml')):
        text = manifest.read_text(encoding='utf-8')
        for _, name in re.findall(r'<(\w*depend)>\s*([^<\s]+)\s*</\1>', text):
            if name.startswith('hl_') or name.startswith(BUILD_TOOL_PREFIXES):
                continue
            key = COVERED_BY.get(name, name)
            if f'`{key}`' not in register:
                errors.append(f'{manifest.relative_to(ROOT)}: dependency {name} has no row in '
                              'docs/dependency_register.md')
    return errors


def main():
    files = repo_files()
    markdown = [name for name in files if name.endswith('.md')]
    link_errors, referenced = check_links(markdown)
    errors = (link_errors + check_media(files, markdown, referenced) + check_releases()
              + check_dependencies())
    warnings = check_status_dates(markdown)
    for warning in warnings:
        print(f'warning: {warning}')
    for error in errors:
        print(f'error: {error}')
    print(f'check_docs: {len(markdown)} Markdown files, {len(errors)} errors, '
          f'{len(warnings)} warnings')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
