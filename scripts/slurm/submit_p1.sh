#!/usr/bin/env bash

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
JOB_TYPE="${1:-}"
if [[ "$JOB_TYPE" == prepare ]]; then
  scripts/dev.sh image
  scripts/dev.sh cpu-run 'colcon build --packages-up-to hl_experiments'
  exit
fi
if ! command -v sbatch >/dev/null 2>&1; then
  echo "sbatch is unavailable; use local parallel runs and leave cluster timing pending." >&2
  exit 2
fi

case "$JOB_TYPE" in
  gazebo)
    ARRAY="${P1_ARRAY:-0,1,4,6%2}"
    if [[ "$ARRAY" =~ %([0-9]+)$ ]]; then
      ARRAY_LIMIT="${BASH_REMATCH[1]}"
    else
      ARRAY_LIMIT=1
    fi
    CONCURRENCY="${P1_CONCURRENCY:-$ARRAY_LIMIT}"
    ;;
  replay)
    CASES_FILE="${2:-}"
    if [[ -z "$CASES_FILE" || ! -f "$CASES_FILE" ]]; then
      echo "usage: $0 replay /path/to/case_list.txt" >&2
      exit 2
    fi
    COUNT="$(python3 -c 'import pathlib,sys; print(sum(bool(line.strip()) and not line.lstrip().startswith("#") for line in pathlib.Path(sys.argv[1]).read_text().splitlines()))' "$CASES_FILE")"
    if [[ "$COUNT" -lt 1 ]]; then
      echo "replay case list is empty: $CASES_FILE" >&2
      exit 2
    fi
    ;;
  *)
    echo "usage: $0 {prepare|gazebo|replay [case_list.txt]}" >&2
    exit 2
    ;;
esac

mkdir -p build/p1_speedup/slurm
if [[ ! -f install/setup.bash ]]; then
  echo "Run $0 prepare before freezing the shared workspace" >&2
  exit 2
fi

if [[ "$JOB_TYPE" == 'gazebo' ]]; then
  SUBMIT_EPOCH="$(date +%s.%N)"
  sbatch --export="ALL,P1_SUBMIT_EPOCH=$SUBMIT_EPOCH,P1_CONCURRENCY=$CONCURRENCY" --array="$ARRAY" \
    scripts/slurm/p1_gazebo_trial.sbatch
else
  SUBMIT_EPOCH="$(date +%s.%N)"
  sbatch --export="ALL,P1_REPLAY_CASES=$CASES_FILE,P1_SUBMIT_EPOCH=$SUBMIT_EPOCH" \
    --array="0-$((COUNT - 1))" scripts/slurm/p1_moveit_replay.sbatch
fi
