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

import csv
import importlib.util
import json
import pathlib
import struct
import subprocess

from hl_msgs.msg import MissionEvent, MissionStatus
from hl_msgs.srv import SetEStop
import pytest
import rclpy
from rclpy.parameter import Parameter
from rosidl_runtime_py import set_message_fields
from std_srvs.srv import Trigger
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


@pytest.mark.parametrize('name', ['record_p0', 'record_p1', 'record_p4'])
def test_profiles_ask_for_messages_sent_before_the_recorder_connected(name):
    """Seen on 2026-12-16: a recording without /robot_description, which is sent only once."""
    profile = record_trial.load_profile(PACKAGE / 'config' / f'{name}.yaml')
    overrides = yaml.safe_load((PACKAGE / 'config' / profile['qos_overrides']).read_text())
    once = {'/robot_description', '/tf_static', '/hl/sim/scenario', '/hl/safety/estop',
            '/hl/grasp_assist/state', '/hl/events'} & set(profile['topics'])
    assert {'/robot_description', '/tf_static'} <= once
    for topic in once:
        assert overrides[topic]['durability'] == 'transient_local', topic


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


def test_operator_buttons_send_requests_that_the_services_accept():
    """A button with a wrong field would fail only when an operator needs it."""
    mission = json.loads((PACKAGE / 'layouts' / 'mission_v1.json').read_text())
    assert sorted(panels(mission['layout'])) == sorted(mission['configById'])
    services = {'/hl/safety/set_estop': SetEStop, '/hl/safety/reset': SetEStop,
                '/hl/mission/pause': Trigger, '/hl/mission/resume': Trigger}
    requests = {}
    for panel, config in mission['configById'].items():
        if panel.startswith('CallService!'):
            request = services[config['serviceName']].Request()
            set_message_fields(request, json.loads(config['requestPayload']))
            requests[config['serviceName']] = request
    assert set(requests) == set(services)
    assert requests['/hl/safety/set_estop'].engaged
    assert not requests['/hl/safety/reset'].engaged


@pytest.mark.parametrize('code_comes_last', (False, True))
def test_kpi_row_separates_simulation_time_from_real_time(tmp_path, monkeypatch, code_comes_last):
    """
    The mission status carries simulation stamps; the logger itself runs on real time.

    The failure code travels on another topic than the final status, so it can come later.
    """
    kpi_logger = load_script('kpi_logger')
    real = [100.0]
    monkeypatch.setattr(kpi_logger.time, 'monotonic', lambda: real[0])
    rclpy.init()
    try:
        node = kpi_logger.KpiLogger(parameter_overrides=[
            Parameter('output_dir', value=str(tmp_path))])
        for step, stamp, state in (
                ('pick', 10, MissionStatus.RUNNING), ('pick', 12, MissionStatus.RUNNING),
                ('pick', 20, MissionStatus.PAUSED), ('place', 25, MissionStatus.RECOVERING)):
            status = MissionStatus(mission_id='p1_x_seed_7', state=state, current_step=step)
            status.header.stamp.sec = stamp
            node._status(status)
        node._event(MissionEvent(mission_id='p1_x_seed_7', name='RECOVERY'))
        failed = MissionEvent(mission_id='p1_x_seed_7', name='MISSION_FAILED',
                              detail='NAV: walk_to_table failed: no path')
        if not code_comes_last:
            node._event(failed)
        real[0] = 140.0
        status = MissionStatus(mission_id='p1_x_seed_7', state=MissionStatus.FAILED)
        status.header.stamp.sec, status.header.stamp.nanosec = 30, 500_000_000
        node._status(status)
        if code_comes_last:
            node._event(failed)
        node.destroy_node()
    finally:
        rclpy.shutdown()
    with (tmp_path / 'trials.csv').open(newline='') as stream:
        row, = csv.DictReader(stream)
    assert float(row['cycle_sim_s']) == 20.5
    assert float(row['cycle_time_s']) == 40.0
    assert row['steps_sim_s'] == 'pick=10.00;paused=5.00;place=5.50'
    assert (row['failure_code'], row['recoveries']) == ('NAV', '1')
    assert row['failure_reason'] == 'walk_to_table failed: no path'


def stakeholder_layout():
    return json.loads((PACKAGE / 'layouts' / 'stakeholder_v1.json').read_text())


def test_the_stakeholder_layout_replays_from_the_demo_profile():
    """The stakeholder sees only what the demo recording holds, and no panel needs a service."""
    layout = stakeholder_layout()
    assert sorted(panels(layout['layout'])) == sorted(layout['configById'])
    kinds = {panel.split('!')[0] for panel in layout['configById']}
    assert {'3D', 'Image', 'Gauge', 'StateTransitions', 'DiagnosticStatusPanel'} <= kinds
    assert not any(panel.startswith('CallService!') for panel in layout['configById'])
    shown = layout_topics(layout)
    shown |= {config['path'].split('.')[0] for config in layout['configById'].values()
              if 'path' in config}
    demo = yaml.safe_load((PACKAGE / 'config' / 'record_demo.yaml').read_text())
    assert shown <= set(demo['topics']), shown - set(demo['topics'])
    assert set(yaml.safe_load((PACKAGE / 'config' / 'record_p2.yaml').read_text())['topics']
               ) <= set(demo['topics'])


@pytest.mark.parametrize('phase', ['p3', 'p4'])
def test_the_walking_layout_replays_from_the_demo_profiles(phase):
    """A walking replay shows camera, LiDAR, costmap, AMCL pose and gait, but no service."""
    layout = json.loads((PACKAGE / 'layouts' / 'walking_v1.json').read_text())
    assert sorted(panels(layout['layout'])) == sorted(layout['configById'])
    assert not any(panel.startswith('CallService!') for panel in layout['configById'])
    scenes = [c['scene'] for p, c in layout['configById'].items() if p.startswith('3D!')]
    assert scenes and all(scene.get('meshUpAxis') == 'z_up' for scene in scenes)
    shown = layout_topics(layout)
    shown |= {config['path'].split('.')[0] for config in layout['configById'].values()
              if 'path' in config}
    assert {'/head_camera/color/image_raw', '/lidar/points', '/amcl_pose', '/imu/data',
            '/cmd_vel', '/odom', '/local_costmap/costmap', '/map'} <= shown
    demo = yaml.safe_load((PACKAGE / 'config' / f'record_{phase}_demo.yaml').read_text())
    assert shown <= set(demo['topics']), shown - set(demo['topics'])
    assert set(yaml.safe_load((PACKAGE / 'config' / f'record_{phase}.yaml').read_text())['topics']
               ) <= set(demo['topics'])
    overrides = yaml.safe_load((PACKAGE / 'config' / demo['qos_overrides']).read_text())
    assert overrides['/map']['durability'] == 'transient_local'


def test_the_kpi_table_lists_the_missions_so_far(tmp_path):
    kpi_logger = load_script('kpi_logger')
    rclpy.init()
    try:
        node = kpi_logger.KpiLogger(parameter_overrides=[
            Parameter('output_dir', value=str(tmp_path)),
            Parameter('locomotion_mode', value='planar')])
        sent = []
        node.diagnostics_pub = type('Publisher', (), {'publish': staticmethod(sent.append)})
        for seed, state, success, seconds in ((0, 'SUCCEEDED', True, 60.0),
                                              (1, 'SUCCEEDED', True, 80.0),
                                              (2, 'FAILED', False, 30.0)):
            node.rows.append({'seed': seed, 'state': state, 'success': success,
                              'cycle_sim_s': seconds, 'failure_code': '' if success else 'NAV'})
        node._publish_table()
        node.destroy_node()
    finally:
        rclpy.shutdown()
    status, = sent[0].status
    table = {item.key: item.value for item in status.values}
    assert (status.name, status.hardware_id) == ('Mission KPIs', 'hl_kpi')
    assert table['Locomotion'] == 'planar base (L1)'
    assert table['Delivered'] == '2 of 3' and table['Failures'] == 'NAV x1'
    assert table['Median time'] == '60.0 s' and table['P90 time'] == '80.0 s'
    assert table['Last mission'] == 'FAILED, seed 2'
