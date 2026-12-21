#!/usr/bin/env python3

"""Archive and identify the exact source, container, scenario, and run settings."""

import argparse
import datetime
import hashlib
import json
import pathlib
import subprocess
import tarfile


ROOT = pathlib.Path(__file__).resolve().parents[1]
SCENARIOS = {  # by mission
    'stationary': pathlib.Path('src/hl_gazebo/config/p1_cell.yaml'),
    'delivery': pathlib.Path('src/hl_gazebo/config/p2_warehouse.yaml'),
}


def _run(*command):
    result = subprocess.run(command, cwd=ROOT, check=True, capture_output=True, text=True)
    return result.stdout.strip()


def _source_files():
    raw = _run('git', 'ls-files', '--cached', '--others', '--exclude-standard', '-z')
    # git still lists a file that was deleted or renamed but not committed yet.
    return [pathlib.Path(item) for item in raw.split('\0')
            if item and (ROOT / item).is_file()]


def _tree_hash(files):
    digest = hashlib.sha256()
    rows = []
    for relative in sorted(files, key=str):
        path = ROOT / relative
        content_hash = hashlib.sha256(path.read_bytes()).hexdigest()
        rows.append({'path': relative.as_posix(), 'sha256': content_hash})
        digest.update(relative.as_posix().encode())
        digest.update(b'\0')
        digest.update(content_hash.encode())
        digest.update(b'\n')
    return digest.hexdigest(), rows


def _archive(files, destination):
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tarfile.open(destination, 'w:gz') as archive:
        for relative in sorted(files, key=str):
            archive.add(ROOT / relative, arcname=relative.as_posix(), recursive=False)
    return hashlib.sha256(destination.read_bytes()).hexdigest()


def _image_info(image):
    image_id = _run('docker', 'image', 'inspect', image, '--format', '{{.Id}}')
    repo_digests = json.loads(_run(
        'docker', 'image', 'inspect', image, '--format', '{{json .RepoDigests}}')) or []
    return {'tag': image, 'image_id': image_id, 'repo_digests': repo_digests}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=pathlib.Path,
                        default=pathlib.Path('build/p1_speedup/frozen'))
    parser.add_argument('--image', default='humanoid-logistics/dev:jazzy')
    parser.add_argument('--mission', choices=list(SCENARIOS), default='stationary')
    parser.add_argument('--scenario', type=pathlib.Path,
                        help='default: the scenario of the mission')
    parser.add_argument('--seeds', default='0,1,4,6')
    parser.add_argument('--grasp-mode', default='assisted')
    parser.add_argument('--grasp-only', action='store_true')
    parser.add_argument('--object-source', default='fiducial')
    parser.add_argument('--camera', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--lidar', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--record', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--groot2', action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument('--feedback', action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument('--headless', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--serial', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--domain-base', type=int, default=60)
    parser.add_argument('--workers', type=int, default=1)
    parser.add_argument('--ik-seed', type=int, default=42)
    parser.add_argument('--ik-seed-pick-lift', type=int, default=-1)
    parser.add_argument('--ik-seed-place-carry', type=int, default=-1)
    parser.add_argument('--cpu-quota', type=float, default=None)
    parser.add_argument('--startup-timeout-s', type=float, default=180.0)
    parser.add_argument('--mission-timeout-s', type=float, default=300.0)
    parser.add_argument('--shutdown-grace-s', type=float, default=2.0)
    args = parser.parse_args(argv)
    if (args.ik_seed < 0 or args.ik_seed_pick_lift < -1 or
            args.ik_seed_place_carry < -1):
        parser.error('IK seeds must be nonnegative; use -1 for no stage override')

    output = (ROOT / args.output_dir).resolve()
    archive_path = output / 'p1_source_snapshot.tar.gz'
    tree_hash, file_hashes = _tree_hash(_source_files())
    archive_hash = _archive(_source_files(), archive_path)
    scenario_path = (ROOT / (args.scenario or SCENARIOS[args.mission])).resolve()
    scenario_hash = hashlib.sha256(scenario_path.read_bytes()).hexdigest()
    settings = {
        'seeds': args.seeds,
        'mission': args.mission,
        'grasp_mode': args.grasp_mode,
        'grasp_only': args.grasp_only,
        'object_source': args.object_source,
        'headless': args.headless,
        'camera': args.camera,
        'lidar': args.lidar,
        'record_mcap': args.record,
        'groot2': args.groot2,
        'action_feedback': args.feedback,
        'serial': args.serial,
        'domain_base': args.domain_base,
        'workers': args.workers,
        'ik_seed': args.ik_seed,
        'ik_seed_pick_lift': args.ik_seed_pick_lift,
        'ik_seed_place_carry': args.ik_seed_place_carry,
        'cpu_quota': args.cpu_quota,
        'startup_timeout_s': args.startup_timeout_s,
        'mission_timeout_s': args.mission_timeout_s,
        'shutdown_grace_s': args.shutdown_grace_s,
    }
    image = _image_info(args.image)
    id_input = json.dumps({
        'tree_sha256': tree_hash, 'archive_sha256': archive_hash,
        'scenario_sha256': scenario_hash, 'image': image, 'settings': settings,
    }, sort_keys=True).encode()
    snapshot_id = hashlib.sha256(id_input).hexdigest()
    manifest = {
        'snapshot_id': snapshot_id,
        'generated_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
        'repository_head': _run('git', 'rev-parse', 'HEAD'),
        'workspace_dirty': bool(_run('git', 'status', '--porcelain')),
        'source_tree_sha256': tree_hash,
        'source_archive': str(archive_path.relative_to(ROOT)),
        'source_archive_sha256': archive_hash,
        'source_files': file_hashes,
        'container': image,
        'scenario': {
            'path': str(scenario_path.relative_to(ROOT)),
            'sha256': scenario_hash,
        },
        'settings': settings,
    }
    manifest_path = output / 'baseline_snapshot.json'
    manifest_path.write_text(json.dumps(manifest, indent=2) + '\n')
    print(json.dumps({
        'snapshot_id': snapshot_id,
        'manifest': str(manifest_path.relative_to(ROOT)),
        'source_archive': str(archive_path.relative_to(ROOT)),
        'container_image_id': image['image_id'],
        'source_tree_sha256': tree_hash,
        'scenario_sha256': scenario_hash,
    }, indent=2))


if __name__ == '__main__':
    main()
