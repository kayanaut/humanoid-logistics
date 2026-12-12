#!/usr/bin/env bash
#SBATCH --job-name=p1-g1
#SBATCH --array=0,1,4,6%2
#SBATCH --cpus-per-task=8
#SBATCH --gres=gpu:1
#SBATCH --mem=16G
#SBATCH --time=00:25:00
#SBATCH --output=build/p1_speedup/slurm/gazebo-%A_%a.log

set -euo pipefail

ROOT="${SLURM_SUBMIT_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
cd "$ROOT"

workspace_relative() {
  case "$1" in
    "$ROOT"/*) printf '%s\n' "${1#"$ROOT"/}" ;;
    /*) echo "path must be inside the workspace: $1" >&2; return 2 ;;
    *) printf '%s\n' "$1" ;;
  esac
}

SEED="${SLURM_ARRAY_TASK_ID:?Submit this script as a Slurm array}"
JOB="${SLURM_ARRAY_JOB_ID:-manual}"
OUTPUT_BASE_REL="$(workspace_relative "${P1_GAZEBO_OUTPUT:-build/p1_speedup/slurm_gazebo/$JOB}")"
OUTPUT_REL="$OUTPUT_BASE_REL/seed_$SEED"
OUTPUT="$ROOT/$OUTPUT_REL"
SNAPSHOT_REL="$(workspace_relative "${P1_SNAPSHOT_MANIFEST:-build/p1_speedup/frozen/baseline_snapshot.json}")"
DOMAIN_BASE="${P1_GAZEBO_DOMAIN_BASE:-64}"
DOMAIN="$(((DOMAIN_BASE + SEED) % 232))"
P1_QUEUE_TIME_S=0
if [[ -n "${P1_SUBMIT_EPOCH:-}" ]]; then
  P1_QUEUE_TIME_S="$(python3 -c 'import sys,time; print(max(0.0, time.time()-float(sys.argv[1])))' "$P1_SUBMIT_EPOCH")"
fi
export P1_QUEUE_TIME_S

# Slurm assigns the task's visible GPU; Compose forwards that allocation into the container.
export P1_GPU_DEVICES="${SLURM_JOB_GPUS:-${CUDA_VISIBLE_DEVICES:?missing GPU allocation}}"
if [[ "$P1_GPU_DEVICES" == *,* || "$P1_GPU_DEVICES" == all ]]; then
  echo "Expected exactly one GPU for this seed" >&2
  exit 2
fi
export P1_CPU_QUOTA="${P1_CPU_QUOTA:-${SLURM_CPUS_PER_TASK:-8}}"
mkdir -p "$OUTPUT" "$ROOT/build/p1_speedup/slurm"

scripts/dev.sh sim-run "python3 src/hl_experiments/scripts/run_p1_campaign.py --seeds '$SEED' --domain '$DOMAIN' --workers '${P1_CONCURRENCY:-2}' --ik-seed '${P1_IK_SEED:-42}' --ik-seed-pick-lift '${P1_IK_SEED_PICK_LIFT:--1}' --ik-seed-place-carry '${P1_IK_SEED_PLACE_CARRY:--1}' --output '$OUTPUT_REL' --run-id 'slurm_${JOB}' --snapshot-manifest '$SNAPSHOT_REL' --grasp-mode assisted --object-source fiducial --camera --lidar --no-groot2 --record --no-feedback"
