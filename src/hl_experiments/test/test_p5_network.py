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
"""The figures of the network study, from logs made by hand."""

import json
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))

import p5_network_study as study  # noqa: E402, I100

MS = 10**6


def write(path, records):
    path.write_text(''.join(json.dumps(record) + '\n' for record in records))


def test_delays_stops_and_stop_requests_come_from_both_logs(tmp_path):
    window = {'kind': 'window', 'transport': 'dds', 'condition': 'no impairment', 'netem': ''}
    write(tmp_path / 'phases.jsonl', [
        {**window, 'phase': 'drive', 'start': 0, 'end': 1000 * MS},
        {**window, 'phase': 'estop', 'start': 2000 * MS, 'end': 3000 * MS}])
    write(tmp_path / 'operator_dds.jsonl', [
        {'kind': 'send', 't': t * MS, 'sent': t * MS} for t in (100, 150, 200)] + [
        {'kind': 'press', 't': 2100 * MS, 'reason': 'dds press 1'},
        {'kind': 'press', 't': 2500 * MS, 'reason': 'dds press 2'}])
    write(tmp_path / 'robot.jsonl', [
        {'kind': 'command', 't': 110 * MS, 'sent': 100 * MS, 'moving': True},
        {'kind': 'command', 't': 180 * MS, 'sent': 150 * MS, 'moving': True},
        {'kind': 'command', 't': 600 * MS, 'sent': 7, 'moving': False},
        {'kind': 'heartbeat', 't': 400 * MS},
        {'kind': 'event', 't': 2150 * MS, 'name': 'ESTOP_ENGAGED', 'detail': 'dds press 1'}])

    (row,) = study.summarize(tmp_path)

    assert row['drive']['sent'] == 3 and row['drive']['delivered'] == 2
    assert row['drive']['delay_ms'] == {'median': 30.0, 'p99': 30.0, 'max': 30.0}
    assert row['drive']['gate_stops'] == 1 and row['drive']['false_estops'] == []
    assert row['drive']['longest_command_gap_ms'] == 820.0
    assert row['drive']['longest_heartbeat_gap_ms'] == 600.0
    assert row['estop'] == {'pressed': 2, 'arrived': 1, 'walked_on_m_max': 0.01,
                            'stop_ms': {'median': 50.0, 'max': 50.0}}


def test_every_condition_has_a_name_of_its_own():
    names = [name for name, _ in study.CONDITIONS]
    assert len(set(names)) == len(names) and names[0] == 'no impairment'
