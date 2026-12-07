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
"""Unit tests of the recording profile and helpers, the Foxglove checker and the layout."""

import importlib.util
import json
import pathlib
import struct
import subprocess

import pytest
import yaml

PACKAGE = pathlib.Path(__file__).resolve().parent.parent


def load_script(name):
    spec = importlib.util.spec_from_file_location(name, PACKAGE / 'scripts' / f'{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


record_trial = load_script('record_trial')
checker = load_script('check_foxglove_bridge')


def test_profile_and_command():
    profile = record_trial.load_profile(PACKAGE / 'config' / 'record_p0.yaml')
    assert profile['name'] == 'p0'
    command = record_trial.build_command(profile, pathlib.Path('/tmp/x'), {'git_sha': 'abc'})
    assert command[:3] == ['ros2', 'bag', 'record']
    assert command[command.index('--storage') + 1] == 'mcap'
    assert command[command.index('--storage-preset-profile') + 1] == 'zstd_fast'
    assert '--use-sim-time' in command
    assert command[command.index('--custom-data') + 1] == 'git_sha=abc'
    topics = command[command.index('--topics') + 1:]
    assert topics == profile['topics']
    assert '/clock' not in topics


def test_git_provenance_without_commits(tmp_path):
    subprocess.run(['git', 'init', '-q', str(tmp_path)], check=True)
    (tmp_path / 'file').write_text('x')
    assert record_trial.git_provenance(tmp_path) == ('uncommitted', True)


def test_git_provenance_outside_a_repository(tmp_path):
    sha, dirty = record_trial.git_provenance(tmp_path / 'missing')
    assert sha == 'uncommitted' and dirty


def test_frame_parsers():
    payload = b'\x01\x02\x03'
    frame = bytes([0x01]) + struct.pack('<IQ', 7, 123456789) + payload
    assert checker.parse_message_data(frame) == (7, 123456789, payload)

    stl = bytes(80) + struct.pack('<I', 1) + bytes(50)
    assert checker.is_binary_stl(stl)
    assert not checker.is_binary_stl(stl[:-1])
    frame = bytes([0x04]) + struct.pack('<IBI', 3, 0, 0) + stl
    assert checker.parse_fetch_asset_response(frame) == (3, True, '', stl)
    frame = bytes([0x04]) + struct.pack('<IBI', 3, 1, 4) + b'nope'
    assert checker.parse_fetch_asset_response(frame) == (3, False, 'nope', b'')


def test_evaluate_reports_missing_pieces():
    required = {'/tf': 'tf2_msgs/msg/TFMessage', '/joint_states': 'sensor_msgs/msg/JointState'}
    report = {'channels': {'/tf': 'tf2_msgs/msg/TFMessage'}, 'messages': {'/tf': 3},
              'asset': {'ok': True}}
    assert checker.evaluate(report, required) == ['/joint_states: not advertised']
    report['channels']['/joint_states'] = 'sensor_msgs/msg/JointState'
    report['messages']['/joint_states'] = 1
    assert checker.evaluate(report, required) == []


def test_mesh_is_allowed_by_the_bridge_launch():
    import re
    spec = importlib.util.spec_from_file_location(
        'foxglove_launch', PACKAGE / 'launch' / 'foxglove.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert any(re.match(p, checker.MESH_URI) for p in module.ASSET_URI_ALLOWLIST)


@pytest.fixture(scope='module')
def layout():
    return json.loads((PACKAGE / 'layouts' / 'engineering_v0.json').read_text())


def panels(tree):
    if isinstance(tree, str):
        return [tree]
    return panels(tree['first']) + panels(tree['second'])


def test_layout_panels_are_configured(layout):
    placed = panels(layout['layout'])
    assert sorted(placed) == sorted(layout['configById'])
    kinds = {p.split('!')[0] for p in placed}
    assert {'3D', 'Image', 'Plot', 'DiagnosticSummary'} <= kinds


def test_3d_panels_load_meshes_z_up(layout):
    """Foxglove turns STL meshes by 90 degrees about X unless the scene says Z-up, as ROS does."""
    scenes = [c['scene'] for p, c in layout['configById'].items() if p.startswith('3D!')]
    assert scenes
    assert all(scene.get('meshUpAxis') == 'z_up' for scene in scenes)


def layout_topics(layout):
    topics = set()
    for config in layout['configById'].values():
        topics |= set(config.get('topics', {}))
        image = config.get('imageMode', {})
        topics |= {image[k] for k in ('imageTopic', 'calibrationTopic') if k in image}
        topics |= {layer['topic'] for layer in config.get('layers', {}).values()
                   if layer.get('sourceType') == 'topic'}
        topics |= {path['value'].split('.')[0] for path in config.get('paths', [])}
        for key in ('topicToRender', 'topicPath'):
            if key in config:
                topics.add(config[key].split('.')[0])
    return topics


def test_layout_topics_are_recorded(layout):
    """Everything the layout shows is in the recording profile, so bags replay the same view."""
    recorded = set(yaml.safe_load((PACKAGE / 'config' / 'record_p0.yaml').read_text())['topics'])
    shown = layout_topics(layout)
    assert shown <= recorded, shown - recorded
    assert {'/lidar/points', '/head_camera/color/image_raw', '/head_camera/depth/image_raw',
            '/robot_description', '/joint_states', '/diagnostics'} <= shown
