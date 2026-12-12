#!/usr/bin/env bash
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
#
# Developer entry point. Everything runs in the pinned container (docker/compose.yaml); the host
# needs only Docker and, for the GPU, the NVIDIA container toolkit.
#
#   scripts/dev.sh image                 build the dev image
#   scripts/dev.sh up | down             start / stop the long-running dev container
#   scripts/dev.sh shell                 interactive shell in the dev container
#   scripts/dev.sh build [colcon args]   colcon build in the dev container
#   scripts/dev.sh test [colcon args]    unit + lint tests (no simulator), like CI
#   scripts/dev.sh sim-test [pkgs...]    simulator-labelled tests (headless, GPU)
#   scripts/dev.sh run <command...>      run a command in the dev container
#   scripts/dev.sh cpu-run <command...>  run without requesting a GPU
#   scripts/dev.sh sim-run <command...>  run an isolated GPU container
#   scripts/dev.sh sim [launch args]     headless simulation: ros2 launch hl_bringup sim.launch.py
#   scripts/dev.sh ci                    the CI job on a clean copy (scripts/ci/run_local.sh)

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export HOST_UID="$(id -u)" HOST_GID="$(id -g)"
COMPOSE=(docker compose -f "${ROOT}/docker/compose.yaml")

ensure_up() {
  if [[ -z "$("${COMPOSE[@]}" ps --status running -q dev 2>/dev/null)" ]]; then
    "${COMPOSE[@]}" up -d dev
  fi
}

in_dev() {
  ensure_up
  local tty=()
  if [[ -t 0 && -t 1 ]]; then tty=(-it); else tty=(-T); fi
  "${COMPOSE[@]}" exec "${tty[@]}" dev /usr/local/bin/hl-entrypoint bash -c "$*"
}

cmd="${1:-help}"
shift || true
case "${cmd}" in
  image) "${COMPOSE[@]}" build dev ;;
  up) "${COMPOSE[@]}" up -d dev ;;
  down) "${COMPOSE[@]}" down ;;
  shell) ensure_up; "${COMPOSE[@]}" exec dev bash ;;
  build) in_dev "colcon build $*" ;;
  test) in_dev "colcon test $* --ctest-args -LE simulator && colcon test-result --verbose" ;;
  sim-test)
    if [[ $# -gt 0 ]]; then sel="--packages-select $*"; else sel=""; fi
    in_dev "colcon test ${sel} --ctest-args -L simulator && colcon test-result --verbose" ;;
  run) in_dev "$*" ;;
  cpu-run)
    export P1_JOB_START_EPOCH="$(date +%s.%N)"
    export P1_CPU_QUOTA="${P1_CPU_QUOTA:-4}"
    "${COMPOSE[@]}" run --rm --no-deps -T planning bash -c "$*" ;;
  sim-run)
    if [[ -n "${SLURM_JOB_ID:-}" ]]; then
      COMPOSE+=(-f "${ROOT}/docker/slurm-gpu.yaml")
    fi
    export P1_JOB_START_EPOCH="$(date +%s.%N)"
    export P1_IMAGE_ID="$(docker image inspect --format '{{.Id}}' humanoid-logistics/dev:jazzy)"
    export P1_CPU_QUOTA="${P1_CPU_QUOTA:-8}"
    "${COMPOSE[@]}" run --rm --no-deps -T sim bash -c "$*" ;;
  sim) in_dev "ros2 launch hl_bringup sim.launch.py headless:=true $*" ;;
  ci) "${ROOT}/scripts/ci/run_local.sh" "$@" ;;
  help|*) sed -n '16,27p' "${BASH_SOURCE[0]}" ;;
esac
