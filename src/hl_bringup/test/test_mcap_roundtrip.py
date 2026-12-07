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
MCAP record and replay (gate G0).

Records 12 s of the full simulation (camera and LiDAR on) with hl_monitoring's recorder, checks
the bag's metadata (storage, provenance, per-topic message counts) and reads every message back,
then replays the bag into an isolated ROS domain and receives every recorded topic there.
Evidence: $HL_EVIDENCE_DIR/mcap_roundtrip/{summary.json, bag_info.txt}.
"""

import json
import os
import pathlib
import subprocess
import sys
import tempfile
import time
import unittest

from launch import LaunchDescription
import launch_testing.actions
import pytest
import rclpy
import rosbag2_py

sys.path.insert(0, os.path.dirname(__file__))
from sim_test_utils import (  # noqa: E402
    activation_sets, evidence_dir, include_sim, share, SimClient)

RECORD_SECONDS = 12
# Topics that publish continuously or are latched; the remaining profile topics are event-driven.
REQUIRED = [
    '/tf', '/tf_static', '/robot_description', '/joint_states', '/imu/data', '/diagnostics',
    '/hl/hal/stats', '/head_camera/color/image_raw', '/head_camera/color/camera_info',
    '/head_camera/depth/image_raw', '/head_camera/depth/camera_info', '/lidar/points',
]
PROBE = pathlib.Path(__file__).resolve().parent / 'replay_probe.py'


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        include_sim(camera=True, lidar=True),
        launch_testing.actions.ReadyToTest(),
    ])


def duration_seconds(duration):
    for attribute, scale in (('nanoseconds', 1e-9), ('total_seconds', None)):
        value = getattr(duration, attribute, None)
        if value is not None:
            return value * scale if scale else value()
    return str(duration)


class TestMcapRoundtrip(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = SimClient('mcap_test')

    @classmethod
    def tearDownClass(cls):
        cls.client.destroy()
        rclpy.shutdown()

    def test_record_and_replay(self):
        sets = activation_sets()
        initial = sets['sets'][sets['initial']]
        self.client.wait_for_states({n: 'active' for n in initial + sets['broadcasters']})
        self.client.spin_for(5.0)  # sensors warm up

        out = evidence_dir('mcap_roundtrip')
        workdir = pathlib.Path(tempfile.mkdtemp(prefix='hl_mcap_'))
        record = subprocess.run(
            [sys.executable, str(share('hl_monitoring').parent.parent / 'lib' / 'hl_monitoring' /
                                 'record_trial.py'),
             '--duration', str(RECORD_SECONDS), '--label', 'mcap_roundtrip',
             '--output', str(workdir), '--seed', '0'],
            capture_output=True, text=True, timeout=RECORD_SECONDS + 90)
        self.assertEqual(record.returncode, 0, record.stdout + record.stderr)
        bag = pathlib.Path(record.stdout.strip().splitlines()[-1])
        self.assertTrue(bag.is_dir(), record.stdout)

        # Metadata: storage, provenance and message counts.
        metadata = rosbag2_py.Info().read_metadata(str(bag), 'mcap')
        counts = {t.topic_metadata.name: t.message_count
                  for t in metadata.topics_with_message_count}
        types = {t.topic_metadata.name: t.topic_metadata.type
                 for t in metadata.topics_with_message_count}
        self.assertEqual(metadata.storage_identifier, 'mcap')
        self.assertTrue(all(f.path.endswith('.mcap') for f in metadata.files))
        custom = dict(metadata.custom_data)
        self.assertIn('git_sha', custom)
        self.assertEqual(custom.get('locomotion_mode'), 'pinned')
        missing = [t for t in REQUIRED if counts.get(t, 0) == 0]
        self.assertFalse(missing, f'not recorded: {missing}; counts {counts}')

        # Every message can be read back.
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                    rosbag2_py.ConverterOptions('', ''))
        read = {}
        while reader.has_next():
            topic, _, _ = reader.read_next()
            read[topic] = read.get(topic, 0) + 1
        self.assertEqual(read, {t: c for t, c in counts.items() if c})

        # Replay into an isolated domain and receive every recorded topic.
        env = dict(os.environ, ROS_DOMAIN_ID=str(int(os.environ.get('ROS_DOMAIN_ID', '0')) + 100))
        topics = [t for t in REQUIRED if counts.get(t)]
        probe = subprocess.Popen(
            [sys.executable, str(PROBE), '--seconds', str(RECORD_SECONDS + 15),
             *[f'{t}:{types[t]}' for t in topics]],
            env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        time.sleep(3.0)
        play = subprocess.run(['ros2', 'bag', 'play', str(bag), '--disable-keyboard-controls'],
                              env=env, capture_output=True, text=True,
                              timeout=RECORD_SECONDS + 60)
        probe_out, probe_err = probe.communicate(timeout=RECORD_SECONDS + 60)
        self.assertEqual(play.returncode, 0, play.stderr)
        received = json.loads(probe_out.strip().splitlines()[-1])
        not_received = [t for t in topics if received.get(t, 0) == 0]

        info = subprocess.run(['ros2', 'bag', 'info', str(bag)], capture_output=True, text=True)
        (out / 'bag_info.txt').write_text(info.stdout)
        summary = {'bag': str(bag), 'custom_data': custom, 'recorded': counts,
                   'read_back': read, 'replayed_received': received,
                   'duration_s': duration_seconds(metadata.duration),
                   'bytes': sum(f.stat().st_size for f in bag.glob('*.mcap'))}
        (out / 'summary.json').write_text(json.dumps(summary, indent=1, default=str))
        self.assertFalse(not_received, f'not received on replay: {not_received}; {probe_err}')
