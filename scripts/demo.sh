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
# Stakeholder demo: replay one delivery in Foxglove, with the Stakeholder layout.
#
# Usage: scripts/demo.sh [SEED | RECORDING.mcap]
#
# With a seed (default 3), the script records one delivery around two unknown obstacles, headless,
# into data/demo/seed_<SEED>/. It takes about 3 minutes and needs the dev image. With an existing
# recording, it only opens the replay. The demo needs no GPU, because Foxglove plays the MCAP file.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LAYOUT="${ROOT}/src/hl_monitoring/layouts/stakeholder_v1.json"
ARGUMENT="${1:-3}"

if [[ -f "${ARGUMENT}" ]]; then
  BAG="$(realpath "${ARGUMENT}")"
else
  [[ "${ARGUMENT}" =~ ^[0-9]+$ ]] || { echo "usage: $0 [SEED | RECORDING.mcap]" >&2; exit 2; }
  RUN="${ROOT}/data/demo/seed_${ARGUMENT}"
  BAG="$(find "${RUN}" -name '*.mcap' 2>/dev/null | sort | head -n 1 || true)"
  if [[ -z "${BAG}" ]]; then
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
fi
[[ -f "${BAG}" ]] || { echo "no recording found" >&2; exit 1; }

echo "Recording: ${BAG}"
echo "Layout:    ${LAYOUT}"
if command -v foxglove-studio > /dev/null; then
  echo "Opening Foxglove. Import the layout once: Layouts > Import from file."
  nohup foxglove-studio "${BAG}" > /dev/null 2>&1 &
else
  echo "Install Foxglove (docs/runbooks/dev_environment.md), open the recording, and import the layout."
fi
