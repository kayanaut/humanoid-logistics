#!/usr/bin/env python3
"""Compare a finished Slurm Gazebo array with its serial run, including queue time."""

import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/hl_experiments/scripts'))
from p1_report import compare, summarize, write_report  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('array_dir', type=Path)
    parser.add_argument('baseline_campaign', type=Path)
    args = parser.parse_args()
    baseline = json.loads(args.baseline_campaign.read_text())
    rows = []
    for seed in baseline['seeds']:
        path = args.array_dir / f'seed_{seed}' / 'campaign.json'
        if path.is_file():
            rows.extend(r for r in json.loads(path.read_text())['trials'] if r['seed'] == seed)
    elapsed = max((r['timings']['elapsed_from_submit_s'] for r in rows), default=0.)
    report = summarize(rows, baseline['seeds'], elapsed, baseline['snapshot_id'], ROOT)
    report['trials'] = rows
    if len(rows) == len(baseline['seeds']):
        compare(report, baseline)
    else:
        report.update(elapsed_s=None, trials_per_hour=None, outcomes_match_serial=False)
    write_report(args.array_dir, report)
    (args.array_dir / 'slurm_array.json').write_text(json.dumps(report, indent=2) + '\n')
    return int(not report['outcomes_match_serial'])


if __name__ == '__main__':
    raise SystemExit(main())
