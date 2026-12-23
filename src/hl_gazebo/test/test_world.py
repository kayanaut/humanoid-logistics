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
"""Static checks of the worlds and of the bridge configuration."""

import pathlib
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest
import yaml

PACKAGE = pathlib.Path(__file__).resolve().parent.parent
WORLDS = sorted((PACKAGE / 'worlds').glob('*.sdf'))
REQUIRED_SYSTEMS = {
    'gz::sim::systems::Physics', 'gz::sim::systems::Sensors', 'gz::sim::systems::Imu',
    'gz::sim::systems::SceneBroadcaster', 'gz::sim::systems::UserCommands',
}
TYPE_PAIRS = {
    'rosgraph_msgs/msg/Clock': 'gz.msgs.Clock',
    'sensor_msgs/msg/Image': 'gz.msgs.Image',
    'sensor_msgs/msg/CameraInfo': 'gz.msgs.CameraInfo',
    'sensor_msgs/msg/PointCloud2': 'gz.msgs.PointCloudPacked',
    'tf2_msgs/msg/TFMessage': 'gz.msgs.Pose_V',
    'std_msgs/msg/Empty': 'gz.msgs.Empty',
    'std_msgs/msg/String': 'gz.msgs.StringMsg',
    'ros_gz_interfaces/msg/Contacts': 'gz.msgs.Contacts',
}
# Everything flows from Gazebo to ROS, except the command that releases the P3 pelvis support.
TO_GAZEBO = {'/hl/p3/release_support'}


@pytest.mark.parametrize('world', WORLDS, ids=lambda p: p.name)
def test_world_physics_and_systems(world):
    root = ET.parse(world).getroot()
    physics = root.find('world/physics')
    assert physics.get('type') == 'dart'
    assert float(physics.find('max_step_size').text) == pytest.approx(0.001)
    assert float(physics.find('real_time_factor').text) == pytest.approx(1.0)
    systems = {p.get('name') for p in root.findall('world/plugin')}
    if world.name == 'p3_flat_control.sdf':  # control trials run without rendering sensors
        assert REQUIRED_SYSTEMS - {'gz::sim::systems::Sensors'} <= systems
        return
    assert REQUIRED_SYSTEMS <= systems
    sensors = root.find("world/plugin[@name='gz::sim::systems::Sensors']")
    assert sensors.find('render_engine').text == 'ogre2'


@pytest.mark.skipif(shutil.which('gz') is None, reason='gz CLI not available')
@pytest.mark.parametrize('world', WORLDS, ids=lambda p: p.name)
def test_world_is_valid_sdf(world):
    result = subprocess.run(['gz', 'sdf', '-k', str(world)], capture_output=True, text=True,
                            timeout=120)
    assert result.returncode == 0, result.stdout + result.stderr
    assert 'Valid' in result.stdout


def test_bridge_configuration():
    entries = yaml.safe_load((PACKAGE / 'config' / 'bridge.yaml').read_text())
    ros_topics = [e['ros_topic_name'] for e in entries]
    assert len(ros_topics) == len(set(ros_topics))
    for entry in entries:
        direction = 'ROS_TO_GZ' if entry['ros_topic_name'] in TO_GAZEBO else 'GZ_TO_ROS'
        assert entry['direction'] == direction, entry
        assert TYPE_PAIRS[entry['ros_type_name']] == entry['gz_type_name'], entry
    assert {'/clock', '/head_camera/color/image_raw', '/head_camera/depth/image_raw',
            '/head_camera/color/camera_info', '/lidar/points',
            '/hl/sim/ground_truth/poses'} <= set(ros_topics)


def without_whitespace(element):
    for item in element.iter():
        item.text = (item.text or '').strip()
        item.tail = (item.tail or '').strip()
    return ET.tostring(element)


def test_the_demo_world_adds_only_light_and_a_floor_texture_to_the_p3_world():
    """The demo world may differ from the gate world by scene, light and floor material."""
    flat = ET.parse(PACKAGE / 'worlds' / 'p3_flat.sdf').getroot()
    demo = ET.parse(PACKAGE / 'worlds' / 'p3_demo.sdf').getroot()
    added = [child for child in demo.find('world') if child.tag in ('scene', 'light')]
    assert sorted(child.tag for child in added) == ['light', 'scene']
    for child in added:
        demo.find('world').remove(child)
    path = "model[@name='ground_plane']/link/visual"
    floor = demo.find('world').find(path)
    texture = floor.find('material/pbr/metal/albedo_map').text
    assert (PACKAGE / 'worlds' / texture).is_file()
    flat_floor = flat.find('world').find(path)
    floor.remove(floor.find('material'))
    floor.append(flat_floor.find('material'))
    assert without_whitespace(demo) == without_whitespace(flat)
