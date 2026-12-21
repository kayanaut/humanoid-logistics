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

"""Run a repeatable one-factor P3 dynamics and velocity tracking matrix."""

import argparse
import copy
import json
import math
import pathlib
import sys
from types import SimpleNamespace
import xml.etree.ElementTree as ET

from run_p3_pilot import run_trial
import yaml


WORLD_FACTORS = {'max_step_size_s', 'physics_engine', 'ground_friction'}


def gazebo_share():
    try:
        from ament_index_python.packages import get_package_share_directory
        return pathlib.Path(get_package_share_directory('hl_gazebo'))
    except ImportError:
        source_share = pathlib.Path(__file__).resolve().parents[2] / 'hl_gazebo'
        if source_share.is_dir():
            return source_share
        raise


def build_world(source, override, output):
    if len(override) != 1:
        raise ValueError('each world override must change exactly one factor')
    factor, value = next(iter(override.items()))
    if factor not in WORLD_FACTORS:
        raise ValueError(f'unsupported world factor: {factor}')
    tree = ET.parse(source)
    world = tree.getroot().find('world')
    physics = world.find('physics')
    if factor == 'max_step_size_s':
        step = float(value)
        if step <= 0.0:
            raise ValueError('max_step_size_s must be positive')
        physics.find('max_step_size').text = f'{step:.9g}'
        rate = physics.find('real_time_update_rate')
        if rate is not None:
            rate.text = f'{1.0 / step:.9g}'
    elif factor == 'physics_engine':
        engine = str(value)
        if engine not in ('dart', 'bullet-featherstone'):
            raise ValueError('physics_engine must be dart or bullet-featherstone')
        physics.set('type', engine)
        physics.set('name', f'{engine}_p3_sweep')
    elif factor == 'ground_friction':
        coefficient = float(value)
        if coefficient <= 0.0:
            raise ValueError('ground_friction must be positive')
        collision = world.find("model[@name='ground_plane']/link/collision")
        surface = collision.find('surface')
        if surface is None:
            surface = ET.SubElement(collision, 'surface')
        friction = surface.find('friction')
        if friction is None:
            friction = ET.SubElement(surface, 'friction')
        ode = friction.find('ode')
        if ode is None:
            ode = ET.SubElement(friction, 'ode')
        for name in ('mu', 'mu2'):
            element = ode.find(name)
            if element is None:
                element = ET.SubElement(ode, name)
            element.text = f'{coefficient:.9g}'
    output.parent.mkdir(parents=True, exist_ok=True)
    tree.write(output, encoding='utf-8', xml_declaration=True)
    return output


def run_case(case_id, profile, launch_args, world_override, repeats, index,
             output, domain_base, timeout_wall, ready_timeout, factor=None, value=None):
    case_dir = output / case_id
    case_dir.mkdir(parents=True, exist_ok=True)
    overrides = copy.deepcopy(launch_args)
    if world_override:
        base_world = gazebo_share() / 'worlds' / 'p3_flat.sdf'
        world_path = build_world(base_world, world_override, case_dir / 'world.sdf')
        overrides['world'] = str(world_path)
    trial_args = SimpleNamespace(
        output=case_dir, profile=profile, domain_base=domain_base + index * repeats,
        timeout_wall=timeout_wall, ready_timeout=ready_timeout, launch_args=overrides)
    results = [run_trial(trial, trial_args) for trial in range(repeats)]
    tracking_sum = tracking_samples = 0.0
    rtfs = []
    for result in results:
        metrics = result.get('metrics', {})
        count = metrics.get('unsupported_velocity_tracking_samples', 0)
        rmse = metrics.get('unsupported_velocity_rmse_xy_m_s')
        if count and rmse is not None:
            tracking_sum += float(rmse) ** 2 * count
            tracking_samples += count
        if result.get('real_time_factor') is not None:
            rtfs.append(result['real_time_factor'])
    case = {
        'case': case_id,
        'profile': profile,
        'launch_args': overrides,
        'world_override': world_override,
        'factor': factor,
        'value': value,
        'trials_requested': repeats,
        'trials': results,
        'completed': sum(result['result'] == 'complete' for result in results),
        'falls': sum(result['result'] == 'fall' for result in results),
        'infrastructure_failures': sum(
            result['result'] in ('timeout', 'infrastructure_failure') for result in results),
        'unsupported_velocity_rmse_xy_m_s': math.sqrt(tracking_sum / tracking_samples)
        if tracking_samples else None,
        'unsupported_velocity_tracking_samples': tracking_samples,
        'minimum_real_time_factor': min(rtfs) if rtfs else None,
        'mean_total_wall_s': sum(result['total_wall_s'] for result in results) / len(results),
    }
    (case_dir / 'case.json').write_text(json.dumps(case, indent=2) + '\n')
    return case


def markdown_report(summary):
    rows = [
        '# P3 alignment results',
        '',
        '| Case | Factor | Complete / requested | Falls | Unsupported planar RMSE [m/s] '
        '| Min RTF | Mean wall [s] |',
        '|---|---|---:|---:|---:|---:|---:|',
    ]
    for case in summary['cases']:
        factor = 'baseline' if case['factor'] is None else \
            f"{case['factor']} = {case['value']}"
        rmse = case['unsupported_velocity_rmse_xy_m_s']
        rtf = case['minimum_real_time_factor']
        rmse_text = f'{rmse:.4f}' if rmse is not None else 'n/a'
        if rtf is not None:
            rtf_text = f'{rtf:.3f}'
        else:
            rtf_text = 'n/a'
        rows.append(
            f"| {case['case']} | {factor} | {case['completed']} / "
            f"{case['trials_requested']} | {case['falls']} | {rmse_text} | "
            f"{rtf_text} | {case['mean_total_wall_s']:.2f} |")
    rows += ['', 'The report uses only samples with the pelvis support released.',
             'The campaign JSON retains every trial outcome, metric, log, and MCAP path.', '']
    return '\n'.join(rows)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--matrix', type=pathlib.Path, required=True)
    parser.add_argument('--output', type=pathlib.Path, default=pathlib.Path('data/p3/alignment'))
    parser.add_argument('--trials', type=int, default=None,
                        help='Override the repeat count in the matrix')
    parser.add_argument('--domain-base', type=int, default=150)
    parser.add_argument('--timeout-wall', type=float, default=600.0)
    parser.add_argument('--ready-timeout', type=float, default=120.0)
    args = parser.parse_args(argv)
    matrix = yaml.safe_load(args.matrix.read_text())
    profile = matrix.get('profile', 'velocity_step')
    repeats = (args.trials if args.trials is not None else
               int(matrix.get('repeats', 3)))
    baseline = matrix.get('baseline_launch_args', {})
    if profile not in ('pilot', 'reference', 'velocity_step', 'velocity_ramp', 'turn_step'):
        parser.error(f'unsupported P3 profile: {profile}')
    if repeats < 1:
        parser.error('trial repeats must be positive')
    if not isinstance(baseline, dict):
        parser.error('baseline_launch_args must be a mapping')
    cases = [{'id': 'baseline', 'launch_args': baseline, 'world_override': {}}]
    seen_ids = {'baseline'}
    for variant in matrix.get('variants', []):
        case_id = variant.get('id', '<unnamed>')
        if case_id in seen_ids:
            parser.error(f'duplicate P3 alignment case: {case_id}')
        seen_ids.add(case_id)
        launch_args = variant.get('launch_args', {})
        world_override = variant.get('world_override', {})
        if bool(launch_args) == bool(world_override):
            parser.error(f"{variant.get('id', '<unnamed>')}: set one launch or world override")
        if launch_args and len(launch_args) != 1:
            parser.error(f'{case_id}: vary one launch argument per case')
        for name, value in launch_args.items():
            if name in baseline and str(baseline[name]) == str(value):
                parser.error(f'{case_id}: {name} must differ from its baseline')
        if world_override and len(world_override) != 1:
            parser.error(f'{case_id}: vary one world factor per case')
        args_by_name = dict(baseline)
        args_by_name.update({name: str(value) for name, value in launch_args.items()})
        cases.append({
            'id': case_id, 'launch_args': args_by_name,
            'world_override': world_override,
            'factor': variant.get('factor'), 'value': variant.get('value'),
        })

    args.output.mkdir(parents=True, exist_ok=True)
    results = []
    for index, case in enumerate(cases):
        results.append(run_case(
            case['id'], profile, case['launch_args'], case['world_override'], repeats, index,
            args.output, args.domain_base, args.timeout_wall, args.ready_timeout,
            case.get('factor'), case.get('value')))
    summary = {
        'profile': profile, 'repeats_per_case': repeats,
        'baseline_launch_args': baseline, 'cases': results,
        'wall_total_s': sum(trial['total_wall_s'] for case in results
                            for trial in case['trials']),
        'infrastructure_failures': sum(case['infrastructure_failures'] for case in results),
    }
    summary_path = args.output / 'alignment_campaign.json'
    summary_path.write_text(json.dumps(summary, indent=2) + '\n')
    report_path = args.output / 'alignment_report.md'
    report_path.write_text(markdown_report(summary))
    print(summary_path)
    print(report_path)
    return 1 if summary['infrastructure_failures'] else 0


if __name__ == '__main__':
    sys.exit(main())
