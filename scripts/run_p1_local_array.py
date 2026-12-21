#!/usr/bin/env python3

"""Run independent full sensor trials in isolated local containers."""

import argparse
import concurrent.futures
import datetime
import json
import os
import pathlib
import shlex
import subprocess
import sys
import time


ROOT = pathlib.Path(__file__).resolve().parents[1]
RUNNER = pathlib.Path('src/hl_experiments/scripts/run_p1_campaign.py')
DEV = ROOT / 'scripts/dev.sh'
sys.path.insert(0, str(ROOT / RUNNER.parent))
from p1_report import compare, summarize, write_report  # noqa: E402


def parse_seeds(value):
    seeds = []
    for token in value.split(','):
        token = token.strip()
        if not token:
            continue
        if '-' in token:
            first, last = (int(part) for part in token.split('-', 1))
            if last < first:
                raise argparse.ArgumentTypeError('range end must be >= start')
            seeds.extend(range(first, last + 1))
        else:
            seeds.append(int(token))
    if not seeds:
        raise argparse.ArgumentTypeError('at least one seed is required')
    if len(set(seeds)) != len(seeds):
        raise argparse.ArgumentTypeError('seeds must be unique')
    return seeds


def _workspace_path(value):
    path = pathlib.Path(value)
    if not path.is_absolute():
        path = ROOT / path
    path = path.resolve()
    try:
        return path.relative_to(ROOT)
    except ValueError as error:
        raise ValueError(f'{path} must be inside {ROOT}') from error


def _run_seed(seed, ordinal, args, output):
    task_root = output / f'task_seed_{seed}'
    task_root_relative = task_root.relative_to(ROOT)
    task_root.mkdir(parents=True, exist_ok=True)
    domain = (args.domain_base + ordinal) % 232
    runner_args = [
        'python3', RUNNER.as_posix(), '--seeds', str(seed), '--domain', str(domain),
        '--workers', str(args.workers), '--output', task_root_relative.as_posix(),
        '--ik-seed', str(args.ik_seed),
        '--ik-seed-pick-lift', str(args.ik_seed_pick_lift),
        '--ik-seed-place-carry', str(args.ik_seed_place_carry),
        '--mission', args.mission, '--run-id', args.run_id,
        '--snapshot-manifest', args.snapshot_manifest.as_posix(),
        '--grasp-mode', 'assisted', '--object-source', 'fiducial', '--camera', '--lidar',
        '--no-groot2', '--record', '--no-feedback',
        *(item for value in args.launch_arg for item in ('--launch-arg', value)),
    ]
    command = [str(DEV), 'sim-run', shlex.join(runner_args)]
    started = time.monotonic()
    log_path = output / 'worker_logs' / f'seed_{seed}.log'
    log_path.parent.mkdir(parents=True, exist_ok=True)
    environment = os.environ.copy()
    with log_path.open('w') as stream:
        result = subprocess.run(command, cwd=ROOT, env=environment,
                                stdout=stream, stderr=subprocess.STDOUT, check=False)
    return {
        'seed': seed,
        'domain': domain,
        'exit_code': result.returncode,
        'elapsed_s': round(time.monotonic() - started, 3),
        'worker_log': log_path.relative_to(ROOT).as_posix(),
        'task_output': task_root.relative_to(ROOT).as_posix(),
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seeds', type=parse_seeds, default=parse_seeds('0,1,4,6'))
    parser.add_argument('--workers', type=int, choices=(1, 2, 3, 4), default=2)
    parser.add_argument('--mission', choices=['stationary', 'delivery'], default='stationary')
    parser.add_argument('--ik-seed', type=int, default=42)
    parser.add_argument('--ik-seed-pick-lift', type=int, default=-1)
    parser.add_argument('--ik-seed-place-carry', type=int, default=-1)
    parser.add_argument('--output', type=pathlib.Path,
                        default=pathlib.Path('build/p1_speedup/local'))
    parser.add_argument('--run-id', default='p1_local')
    parser.add_argument('--snapshot-manifest', type=pathlib.Path,
                        default=pathlib.Path('build/p1_speedup/frozen/baseline_snapshot.json'))
    parser.add_argument('--domain-base', type=int, default=60)
    parser.add_argument('--baseline-campaign', type=pathlib.Path)
    parser.add_argument('--launch-arg', action='append', default=[], metavar='NAME:=VALUE',
                        help='extra launch argument, e.g. obstacles:=2')
    args = parser.parse_args(argv)
    if args.workers < 1:
        parser.error('--workers must be at least one')
    if (args.ik_seed < 0 or args.ik_seed_pick_lift < -1 or
            args.ik_seed_place_carry < -1):
        parser.error('IK seeds must be nonnegative; use -1 for no stage override')
    try:
        args.output = _workspace_path(args.output)
        args.snapshot_manifest = _workspace_path(args.snapshot_manifest)
        if args.baseline_campaign:
            args.baseline_campaign = _workspace_path(args.baseline_campaign)
    except ValueError as error:
        parser.error(str(error))
    manifest_path = ROOT / args.snapshot_manifest
    if not manifest_path.is_file():
        parser.error(f'snapshot manifest does not exist: {manifest_path}')
    output = ROOT / args.output
    if output.exists() and any(output.iterdir()):
        parser.error('use an empty array output directory')
    output.mkdir(parents=True, exist_ok=True)
    snapshot_id = json.loads(manifest_path.read_text())['snapshot_id']
    started = time.monotonic()
    tasks = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as pool:
        futures = {
            pool.submit(_run_seed, seed, index, args, output): seed
            for index, seed in enumerate(args.seeds)
        }
        for future in concurrent.futures.as_completed(futures):
            row = future.result()
            tasks.append(row)
            print(f"seed={row['seed']} exit={row['exit_code']} "
                  f"elapsed={row['elapsed_s']:.1f} s", flush=True)
    elapsed = time.monotonic() - started
    trial_rows = []
    for task in sorted(tasks, key=lambda row: row['seed']):
        campaign_path = ROOT / task['task_output'] / 'campaign.json'
        if campaign_path.is_file():
            child = json.loads(campaign_path.read_text())
            for row in child.get('trials', []):
                if row['seed'] == task['seed']:
                    row['worker_error'] = task['exit_code'] != int(not row['success'])
                    trial_rows.append(row)
    report = {
        'generated_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
        'workers': args.workers,
        'mission': args.mission,
        'launch_args': list(args.launch_arg),
        'complete_mcap_count': sum(bool(r['bag'] and (ROOT / r['bag']).is_file())
                                   for r in trial_rows),
        'complete_kpi_count': sum(r['kpi_complete'] for r in trial_rows),
        'detection_measured_count': sum(r['detection_measured'] for r in trial_rows),
        'ik_seed': args.ik_seed,
        'ik_seed_pick_lift': args.ik_seed_pick_lift,
        'ik_seed_place_carry': args.ik_seed_place_carry,
        'snapshot_id': snapshot_id,
        'snapshot_manifest': args.snapshot_manifest.as_posix(),
        'tasks': sorted(tasks, key=lambda row: row['seed']),
        'trials': trial_rows,
    }
    report.update(summarize(trial_rows, args.seeds, elapsed, snapshot_id, ROOT))
    if args.baseline_campaign:
        compare(report, json.loads((ROOT / args.baseline_campaign).read_text()))
    write_report(output, report)
    report_path = output / 'local_array.json'
    report_path.write_text(json.dumps(report, indent=2) + '\n')
    print(f"local array: {report['successes']}/{len(args.seeds)} succeeded; "
          f"{elapsed:.1f} s; {report['trials_per_hour']:.2f} trials/hour")
    print(f'report: {report_path.relative_to(ROOT)}')
    complete = (len(trial_rows) == len(args.seeds) and
                report['complete_trial_evidence_count'] == len(args.seeds))
    return 0 if complete else 1


if __name__ == '__main__':
    raise SystemExit(main())
