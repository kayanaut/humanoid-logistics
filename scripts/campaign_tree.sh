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
# Copy the working tree, build it and print its path. Run campaigns from the copy: the packages
# are installed as symlinks, so an edit in the original tree would change a run in progress.
# Usage: scripts/campaign_tree.sh NAME        (creates build/campaigns/NAME)

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NAME="${1:?usage: scripts/campaign_tree.sh NAME}"
[[ "${NAME}" =~ ^[A-Za-z0-9_-]+$ ]] || { echo "invalid name: ${NAME}" >&2; exit 2; }
COPY="${ROOT}/build/campaigns/${NAME}"
[[ ! -e "${COPY}" ]] || { echo "${COPY} already exists" >&2; exit 2; }
mkdir -p "${COPY}/build"

rsync -a \
  --exclude '/build/' --exclude '/install/' --exclude '/log/' \
  --exclude '/build_*/' --exclude '/install_*/' --exclude '/log_*/' \
  --exclude '/data/' --exclude '__pycache__/' --exclude '.pytest_cache/' \
  "${ROOT}/" "${COPY}/"
# The container mounts every tree at the same path, so existing build results stay valid.
for package in "${ROOT}"/src/*/; do
  package="$(basename "${package}")"
  if [[ -d "${ROOT}/build/${package}" ]]; then
    rsync -a "${ROOT}/build/${package}" "${COPY}/build/"
  fi
done
[[ ! -d "${ROOT}/install" ]] || rsync -a "${ROOT}/install" "${COPY}/"

"${COPY}/scripts/dev.sh" cpu-run "colcon build --parallel-workers 1" >&2
echo "${COPY}"
