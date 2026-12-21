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
# Run the CI job locally, exactly as GitHub Actions does: a clean copy of the working tree
# (without build artefacts) is mounted into the 'ci' image and scripts/ci/build_and_test.sh runs
# there. Usage: scripts/ci/run_local.sh [--build]   (--build rebuilds the ci image first)

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
IMAGE="${HL_CI_IMAGE:-humanoid-logistics/ci:jazzy}"

if [[ "${1:-}" == "--build" ]]; then
  docker compose -f "${ROOT}/docker/compose.yaml" build ci
fi

COPY="$(mktemp -d "${TMPDIR:-/tmp}/hl-ci.XXXXXX")"
rsync -a --delete \
  --exclude '/build/' --exclude '/install/' --exclude '/log/' \
  --exclude '/build_*/' --exclude '/install_*/' --exclude '/log_*/' \
  --exclude '/data/' --exclude '__pycache__/' --exclude '.pytest_cache/' \
  "${ROOT}/" "${COPY}/"

set +e
MEMORY="${HL_MEMORY_LIMIT:-5g}"  # fail in the container instead of freezing the host
docker run --rm --memory "${MEMORY}" --memory-swap "${MEMORY}" \
  -v "${COPY}:/workspaces/humanoid-logistics" \
  -e HOST_UID="$(id -u)" -e HOST_GID="$(id -g)" \
  "${IMAGE}" \
  bash -c 'scripts/ci/build_and_test.sh; rc=$?; chown -R "${HOST_UID}:${HOST_GID}" /workspaces/humanoid-logistics; exit $rc'
RC=$?
set -e

if [[ ${RC} -eq 0 ]]; then
  rm -rf "${COPY}"
  echo "Local CI: PASSED"
else
  echo "Local CI: FAILED (exit ${RC}). The CI workspace is kept for inspection: ${COPY}"
fi
exit ${RC}
