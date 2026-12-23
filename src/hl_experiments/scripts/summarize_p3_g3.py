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

"""Combine independent P3 course and no-box station campaign evidence for G3."""

import argparse
import json
import pathlib
import sys


REQUIRED_CHECKS = {
    'course': {
        'course_is_at_least_20_m_with_4_turns',
        'at_least_20_independent_course_trials',
        'every_course_trial_completed',
        'no_falls',
        'mcap_recording_for_every_trial',
        'averaged_velocity_rmse_below_0p1_m_s',
        'minimum_rtf_at_least_0p5',
    },
    'station_mission': {
        'at_least_20_independent_station_trials',
        'no_falls',
        'mcap_recording_for_every_trial',
        'station_navigation_success_at_least_90_percent',
    },
}


def load_campaign(path, required_scope):
    campaign = json.loads(path.read_text())
    if campaign.get('gate_scope') != required_scope:
        raise ValueError(f'{path} must have gate_scope={required_scope!r}')
    checks = campaign.get('gate_checks')
    if not isinstance(checks, dict) or not checks:
        raise ValueError(f'{path} has no gate checks')
    if set(checks) != REQUIRED_CHECKS[required_scope]:
        raise ValueError(f'{path} gate checks do not match the {required_scope} schema')
    if campaign.get('gate_pass') != all(checks.values()):
        raise ValueError(f'{path} gate_pass disagrees with its gate checks')
    return campaign


def combine(course, station, course_path, station_path):
    checks = {
        'course_gate_passed': course['gate_pass'],
        'station_mission_gate_passed': station['gate_pass'],
    }
    return {
        'gate': 'G3',
        'g3_checks': checks,
        'g3_pass': all(checks.values()),
        'course_campaign': str(course_path),
        'station_campaign': str(station_path),
        'course_gate_checks': course['gate_checks'],
        'station_gate_checks': station['gate_checks'],
        'course_trials_started': course.get('trials_started', 0),
        'station_trials_started': station.get('trials_started', 0),
        'course_fall_count': course.get('fall_count'),
        'station_fall_count': station.get('fall_count'),
        'station_navigation_success_rate': station.get('navigation_success_rate'),
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--course-campaign', type=pathlib.Path, required=True)
    parser.add_argument('--station-campaign', type=pathlib.Path, required=True)
    parser.add_argument('--output', type=pathlib.Path, required=True)
    args = parser.parse_args(argv)
    try:
        course = load_campaign(args.course_campaign, 'course')
        station = load_campaign(args.station_campaign, 'station_mission')
        summary = combine(course, station, args.course_campaign, args.station_campaign)
    except (OSError, ValueError, json.JSONDecodeError) as error:
        print(f'summarize_p3_g3: {error}', file=sys.stderr)
        return 2
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(summary, indent=2) + '\n')
    print(args.output)
    return 0 if summary['g3_pass'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
