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

import json
import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))
from summarize_p3_g3 import REQUIRED_CHECKS, combine, load_campaign  # noqa: E402, I100, I101


def write_campaign(path, scope, passed):
    checks = {key: passed for key in REQUIRED_CHECKS[scope]}
    path.write_text(json.dumps({
        'gate_scope': scope,
        'gate_checks': checks,
        'gate_pass': passed,
        'trials_started': 20,
        'fall_count': 0,
        'navigation_success_rate': 0.95 if scope == 'station_mission' else None,
    }))


def test_combined_gate_requires_course_and_station_campaigns(tmp_path):
    course_path = tmp_path / 'course.json'
    station_path = tmp_path / 'stations.json'
    write_campaign(course_path, 'course', True)
    write_campaign(station_path, 'station_mission', True)

    summary = combine(load_campaign(course_path, 'course'),
                      load_campaign(station_path, 'station_mission'),
                      course_path, station_path)

    assert summary['g3_pass']
    assert summary['g3_checks'] == {
        'course_gate_passed': True,
        'station_mission_gate_passed': True,
    }


def test_failed_station_campaign_keeps_g3_unpassed(tmp_path):
    course_path = tmp_path / 'course.json'
    station_path = tmp_path / 'stations.json'
    write_campaign(course_path, 'course', True)
    write_campaign(station_path, 'station_mission', False)

    summary = combine(load_campaign(course_path, 'course'),
                      load_campaign(station_path, 'station_mission'),
                      course_path, station_path)

    assert not summary['g3_pass']


def test_campaign_scope_must_match_requested_evidence(tmp_path):
    path = tmp_path / 'course.json'
    write_campaign(path, 'station_mission', True)

    with pytest.raises(ValueError, match='gate_scope'):
        load_campaign(path, 'course')


def test_campaign_pass_flag_must_match_individual_checks(tmp_path):
    path = tmp_path / 'course.json'
    checks = {key: True for key in REQUIRED_CHECKS['course']}
    checks['no_falls'] = False
    path.write_text(json.dumps({
        'gate_scope': 'course', 'gate_checks': checks, 'gate_pass': True,
    }))

    with pytest.raises(ValueError, match='disagrees'):
        load_campaign(path, 'course')


def test_campaign_with_missing_gate_check_is_rejected(tmp_path):
    path = tmp_path / 'course.json'
    path.write_text(json.dumps({
        'gate_scope': 'course', 'gate_checks': {'no_falls': True}, 'gate_pass': True,
    }))

    with pytest.raises(ValueError, match='schema'):
        load_campaign(path, 'course')
