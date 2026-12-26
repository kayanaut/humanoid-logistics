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
"""The Gate 4 evidence: a lost box, the figures and the planar baseline."""

import csv
import json
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))

import summarize_p4_g4 as evidence  # noqa: E402, I100


def step(name, arms, box, robot=(1.9, 0.0, 0.0)):
    return {'step': name, 'arms': arms, 'box': list(box), 'robot': list(robot),
            'believed': [robot[0] + 0.05, robot[1], robot[2]]}


def trial(*steps, success=True):
    return {'box': {'kind': 'tote_300', 'mass': 0.8, 'pose': [2.3, 0.0, 0.85, 0.0]},
            'steps': [step('pick', 'home', (2.3, 0.0, 0.85))] + list(steps),
            'events': [{'name': 'RECOVERY'}],
            'result': {'success': success, 'failure_code': '' if success else 'PLACE'}}


def test_a_box_that_stays_behind_counts_as_lost():
    lifted = step('leave_table', 'holding', (2.25, 0.0, 0.97))
    carried = step('walk_to_truck', 'holding', (1.5, 0.0, 0.97), (1.2, 0.0, 0.0))
    back_on_table = step('walk_to_truck', 'holding', (2.25, 0.0, 0.85), (1.2, 0.0, 0.0))
    on_floor = step('walk_to_truck', 'holding', (1.4, 0.0, 0.1), (1.2, 0.0, 0.0))
    assert evidence.carry(trial(lifted, carried)) == (True, False)
    assert evidence.carry(trial(lifted, back_on_table)) == (True, True)
    assert evidence.carry(trial(lifted, on_floor)) == (True, True)
    never_left = trial(step('leave_table', 'holding', (2.3, 0.0, 0.85)))
    assert evidence.carry(never_left) == (False, False)
    # After the place, the hands let go, so a distant box is where it belongs.
    assert evidence.carry(trial(lifted, step('leave_truck', 'reaching', (0.4, 2.7, 0.9)))) \
        == (True, False)


def test_a_repeated_approach_counts_with_its_total_time():
    names = (('approach_slot', 10.0), ('step_back_from_slot', 100.0), ('approach_slot', 105.0),
             ('place', 125.0))
    report = {'steps': [{'step': name, 'sim_s': start} for name, start in names],
              'events': [{'name': 'RECOVERY', 'sim_s': 100.0},
                         {'name': 'MISSION_SUCCEEDED', 'sim_s': 131.0}]}
    assert evidence.step_times(report) == {
        'approach_slot': 110.0, 'step_back_from_slot': 5.0, 'place': 6.0}
    assert evidence.step_times({}) == {}
    trials = [{'approach_box_s': '4.0', 'approach_slot_s': 110.0}, {'approach_slot_s': 20.0},
              {'approach_box_s': 5.0, 'approach_slot_s': None}]
    assert evidence.group_medians(trials)['approaches'] == 20.0


def test_the_evidence_holds_one_row_per_seed_and_the_planar_baseline(tmp_path, monkeypatch):
    run = tmp_path / 'tree' / 'build' / 'g4'
    reports = {
        800: trial(step('leave_table', 'holding', (2.25, 0.0, 0.97))),
        801: trial(step('leave_table', 'holding', (2.25, 0.0, 0.97)),
                   step('walk_to_truck', 'holding', (2.25, 0.0, 0.85), (1.0, 0.0, 0.0)),
                   success=False),
    }
    records = []
    for seed, report in reports.items():
        (run / f'seed_{seed}' / 'bags' / 'one').mkdir(parents=True)
        (run / f'seed_{seed}' / 'bags' / 'one' / 'one.mcap').write_bytes(b'recording')
        (run / f'seed_{seed}' / 'delivery.json').write_text(json.dumps(report))
        records.append({
            'seed': seed, 'success': report['result']['success'], 'walked_m': 100.0,
            'failure_code': report['result']['failure_code'], 'duration_s': 120.0,
            'placed_m': 0.004, 'fell': False, 'dropped': False,
        })
    (run / 'summary.json').write_text(json.dumps({'records': records, 'g4_pass': False}))
    (run / 'config.json').write_text(json.dumps(
        {'output': '/workspaces/humanoid-logistics/build/g4', 'trials': 2}))
    planar = tmp_path / 'planar.csv'
    planar.write_text('success,failure_reason,mission_sim_s,box_mass_kg\n'
                      'True,,80.0,0.5\nTrue,,90.0,1.5\n')
    monkeypatch.setattr(sys, 'argv', [
        'summarize_p4_g4.py', str(run), '--output', str(tmp_path / 'out'),
        '--planar-csv', str(planar)])
    evidence.main()

    result = json.loads((tmp_path / 'out' / 'g4_delivery.json').read_text())
    figures = result['figures']
    assert (figures['delivered'], figures['carried'], figures['lost_while_carrying']) == (1, 2, 1)
    assert figures['failures_by_code'] == {'PLACE': 1}
    assert figures['falls_per_100_m_95_upper'] == 1.5
    assert figures['amcl_error_at_pick_cm']['max'] == 5.0
    assert result['config']['output'] == 'build/g4'
    assert result['planar_baseline']['median_duration_s'] == 85.0
    assert result['planar_baseline']['dropped'] == 0
    with (tmp_path / 'out' / 'g4_delivery.csv').open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    assert [row['seed'] for row in rows] == ['800', '801']
    assert rows[0]['sha256'] == evidence.sha256(run / 'seed_800' / 'bags' / 'one' / 'one.mcap')
    assert rows[0]['bag'] == 'build/g4/seed_800/bags/one/one.mcap'
