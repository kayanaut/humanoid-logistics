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
# Demo: replay one run in Foxglove.
#
# Usage: scripts/demo.sh [SEED | RECORDING.mcap]      one delivery (P2), Stakeholder layout
#        scripts/demo.sh p3 [SEED | RECORDING.mcap]   one walking station mission (P3), Walking layout
#        scripts/demo.sh p4 [SEED | RECORDING.mcap]   one walking delivery (P4), Walking layout
#
# With a seed (default 3 for P2, 400 for P3, 839 for P4), the script records one run, headless,
# into data/demo/seed_<SEED>/ (p3_seed_<SEED>/ and p4_seed_<SEED>/ for P3 and P4). A P2 delivery
# takes about 3 minutes, a walking mission about 5 and a walking delivery 8 to 11. All need the
# dev image and a built workspace. With an existing recording, the script only opens the replay. The
# replay needs no GPU, because Foxglove plays the MCAP file.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ "${1:-}" == "p3" ]]; then
  PHASE=p3
  shift
  LAYOUT="${ROOT}/src/hl_monitoring/layouts/walking_v1.json"
  ARGUMENT="${1:-400}"
elif [[ "${1:-}" == "p4" ]]; then
  PHASE=p4
  shift
  LAYOUT="${ROOT}/src/hl_monitoring/layouts/walking_v1.json"
  ARGUMENT="${1:-839}"
else
  PHASE=p2
  LAYOUT="${ROOT}/src/hl_monitoring/layouts/stakeholder_v1.json"
  ARGUMENT="${1:-3}"
fi

if [[ -f "${ARGUMENT}" ]]; then
  BAG="$(realpath "${ARGUMENT}")"
else
  [[ "${ARGUMENT}" =~ ^[0-9]+$ ]] || { echo "usage: $0 [p3 | p4] [SEED | RECORDING.mcap]" >&2; exit 2; }
  if [[ "${PHASE}" == "p2" ]]; then RUN="${ROOT}/data/demo/seed_${ARGUMENT}"; else RUN="${ROOT}/data/demo/${PHASE}_seed_${ARGUMENT}"; fi
  BAG="$(find "${RUN}" -name '*.mcap' 2>/dev/null | sort | head -n 1 || true)"
  if [[ -z "${BAG}" && "${PHASE}" == "p2" ]]; then
    echo "Recording one delivery (seed ${ARGUMENT}), about 3 minutes ..."
    cd "${ROOT}"
    python3 scripts/freeze_p1_snapshot.py --mission delivery --output-dir "build/demo_snapshot" \
      --seeds "${ARGUMENT}" --cpu-quota 8 --domain-base 60 > /dev/null
    rm -rf "${RUN}"
    python3 scripts/run_p1_local_array.py --mission delivery --seeds "${ARGUMENT}" --workers 1 \
      --launch-arg obstacles:=2 --launch-arg record_profile:=demo --domain-base 60 \
      --output "data/demo/seed_${ARGUMENT}" --run-id "seed_${ARGUMENT}" \
      --snapshot-manifest build/demo_snapshot/baseline_snapshot.json > /dev/null || true
    # The campaign audit expects the profile of the mission and rejects the demo profile, so its
    # exit code means nothing here. The state of the mission does.
    python3 - "${RUN}/local_array.json" << 'PYTHON'
import json
import sys

trial, = json.load(open(sys.argv[1]))['trials']
print(f"Mission state: {trial['state']}")
PYTHON
    BAG="$(find "${RUN}" -name '*.mcap' | sort | head -n 1)"
  fi
  if [[ -z "${BAG}" && "${PHASE}" == "p3" ]]; then
    echo "Recording one walking mission (seed ${ARGUMENT}) with the camera on, about 5 minutes ..."
    echo "Leave the source tree alone until it ends; the run uses the installed packages."
    cd "${ROOT}"
    rm -rf "${RUN}"
    # The recording profile p3_demo holds the camera image. The mission state sits in result.json.
    scripts/dev.sh sim-run "/usr/local/bin/hl-entrypoint python3 \
      src/hl_experiments/scripts/run_p3_navigation.py --mission --seed ${ARGUMENT} \
      --foot-contact-radius-m 0.005 --camera --record-profile p3_demo \
      --output data/demo/p3_seed_${ARGUMENT} --domain-id 160 --gz-partition demo_p3" > /dev/null || true
    python3 - "${RUN}/trial_00/result.json" << 'PYTHON'
import json
import sys

print(f"Mission result: {json.load(open(sys.argv[1]))['result']}")
PYTHON
    BAG="$(find "${RUN}" -name '*.mcap' | sort | head -n 1)"
  fi
  if [[ -z "${BAG}" && "${PHASE}" == "p4" ]]; then
    echo "Recording one walking delivery (seed ${ARGUMENT}), 8 to 11 minutes ..."
    echo "Leave the source tree alone until it ends; the run uses the installed packages."
    cd "${ROOT}"
    rm -rf "${RUN}"
    # The Gate 4 runner with a profile that holds the camera image. It exits with 1 after a failed
    # delivery, which is still worth a replay.
    scripts/dev.sh sim-run "source install/setup.bash && ros2 run hl_experiments \
      run_p4_delivery.py --trials 1 --seed ${ARGUMENT} --record-profile p4_demo \
      --output data/demo/p4_seed_${ARGUMENT} --domain-id 160" > /dev/null || true
    python3 - "${RUN}/summary.json" << 'PYTHON'
import json
import sys

record, = json.load(open(sys.argv[1]))['records']
print('Mission result:', 'delivered' if record['success'] else record['failure_reason'])
PYTHON
    BAG="$(find "${RUN}" -name '*.mcap' | sort | head -n 1)"
  fi
fi
[[ -f "${BAG}" ]] || { echo "no recording found" >&2; exit 1; }

echo "Recording: ${BAG}"
echo "Layout:    ${LAYOUT}"
if command -v foxglove-studio > /dev/null; then
  echo "Opening Foxglove. Import the layout once: Layouts > Import from file."
  # Foxglove finds the robot meshes (package://hl_description/...) through this variable.
  export ROS_PACKAGE_PATH="${ROOT}/src${ROS_PACKAGE_PATH:+:${ROS_PACKAGE_PATH}}"
  nohup foxglove-studio "${BAG}" > /dev/null 2>&1 &
else
  echo "Install Foxglove (docs/runbooks/dev_environment.md), open the recording, and import the layout."
fi
