#!/usr/bin/env bash
#SBATCH --job-name=p1-replay
#SBATCH --cpus-per-task=4
#SBATCH --mem=8G
#SBATCH --time=00:20:00
#SBATCH --output=build/p1_speedup/slurm/replay-%A_%a.log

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

: "${P1_REPLAY_CASES:?Set P1_REPLAY_CASES to a newline-delimited case list}"
: "${SLURM_ARRAY_TASK_ID:?Submit this script as a Slurm array}"
OUTPUT_ROOT_REL="$(workspace_relative "${P1_REPLAY_OUTPUT:-build/p1_speedup/slurm_replays/${SLURM_ARRAY_JOB_ID:-manual}}")"
OUTPUT_ROOT="$ROOT/$OUTPUT_ROOT_REL"
CASE_FILE="$(awk 'NF && $0 !~ /^[[:space:]]*#/ { print }' "$P1_REPLAY_CASES" | sed -n "$((SLURM_ARRAY_TASK_ID + 1))p")"
if [[ -z "$CASE_FILE" || ! -f "$CASE_FILE" ]]; then
  echo "No replay case at array index $SLURM_ARRAY_TASK_ID in $P1_REPLAY_CASES" >&2
  exit 2
fi
case "$CASE_FILE" in
  "$ROOT"/*) CASE_REL="${CASE_FILE#"$ROOT"/}" ;;
  /*)
    echo "Replay cases must be inside the workspace: $CASE_FILE" >&2
    exit 2
    ;;
  *) CASE_REL="$CASE_FILE" ;;
esac

CASE_NAME="$(basename "$CASE_FILE" .json)"
OUTPUT_REL="$OUTPUT_ROOT_REL/${SLURM_ARRAY_TASK_ID}_$CASE_NAME"
OUTPUT="$ROOT/$OUTPUT_REL"
DOMAIN_BASE="${P1_REPLAY_DOMAIN_BASE:-120}"
DOMAIN="$(((DOMAIN_BASE + SLURM_ARRAY_TASK_ID) % 232))"
P1_QUEUE_TIME_S=0
if [[ -n "${P1_SUBMIT_EPOCH:-}" ]]; then
  P1_QUEUE_TIME_S="$(python3 -c 'import sys,time; print(max(0.0, time.time()-float(sys.argv[1])))' "$P1_SUBMIT_EPOCH")"
fi
export P1_QUEUE_TIME_S
export P1_CPU_QUOTA="${P1_CPU_QUOTA:-${SLURM_CPUS_PER_TASK:-4}}"
mkdir -p "$OUTPUT" "$ROOT/build/p1_speedup/slurm"

REPLAY_CMD=(python3 src/hl_experiments/scripts/replay_p1_case.py
  "$CASE_REL" --output "$OUTPUT_REL" --domain "$DOMAIN" --repeats "${P1_REPEATS:-3}")
if [[ -n "${P1_REPLAY_IK_SEED:-}" ]]; then
  [[ "$P1_REPLAY_IK_SEED" =~ ^(0|[1-9][0-9]*)$ ]] || {
    echo "P1_REPLAY_IK_SEED must be a nonnegative integer" >&2
    exit 2
  }
  REPLAY_CMD+=(--ik-seed "$P1_REPLAY_IK_SEED")
fi
if [[ -n "${P1_REPLAY_MAX_RESEEDS:-}" ]]; then
  [[ "$P1_REPLAY_MAX_RESEEDS" =~ ^[1-9][0-9]*$ ]] || {
    echo "P1_REPLAY_MAX_RESEEDS must be a positive integer" >&2
    exit 2
  }
  REPLAY_CMD+=(--max-reseeds "$P1_REPLAY_MAX_RESEEDS")
fi
if [[ -n "${P1_REPLAY_PLANNER_IDS:-}" ]]; then
  [[ "$P1_REPLAY_PLANNER_IDS" =~ ^[A-Za-z0-9_,]+$ ]] || {
    echo "P1_REPLAY_PLANNER_IDS must be a comma-separated planner list" >&2
    exit 2
  }
  REPLAY_CMD+=(--planner-ids "$P1_REPLAY_PLANNER_IDS")
fi
printf -v REPLAY_CMD_SHELL '%q ' "${REPLAY_CMD[@]}"
scripts/dev.sh cpu-run "${REPLAY_CMD_SHELL% }"
