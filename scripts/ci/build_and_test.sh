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
# The CI job: dependency check, build, and every test that does not need the simulator.
# GitHub Actions and scripts/ci/run_local.sh both run exactly this script inside the 'ci' image.
#
# Simulation tests carry the ctest label 'simulator' and are excluded here (architecture §11);
# run them with scripts/dev.sh sim-test.

set -euo pipefail

WS="${1:-${HL_WS:-$(pwd)}}"
cd "${WS}"

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u

export MAKEFLAGS="${MAKEFLAGS:--j4}"

group() { if [[ -n "${GITHUB_ACTIONS:-}" ]]; then echo "::group::$1"; else echo "=== $1"; fi; }
endgroup() { if [[ -n "${GITHUB_ACTIONS:-}" ]]; then echo "::endgroup::"; fi; }

group "package versions"
# docker/versions.lock is the dependency register's record of the image (docs/dependency_register.md).
# A rebuilt image may carry newer apt packages; report the drift so the register gets updated.
if [[ -f /opt/hl/versions.lock && -f docker/versions.lock ]]; then
  if diff -q docker/versions.lock /opt/hl/versions.lock >/dev/null; then
    echo "The image matches docker/versions.lock."
  else
    echo "warning: the image differs from docker/versions.lock in" \
      "$(diff docker/versions.lock /opt/hl/versions.lock | grep -c '^[<>]') lines:"
    diff docker/versions.lock /opt/hl/versions.lock | grep '^[<>]' | head -n 40 || true
  fi
fi
endgroup

group "rosdep"
rosdep update --rosdistro jazzy -q || echo "warning: rosdep update failed, using the cached index"
rosdep check --from-paths src --ignore-src --rosdistro jazzy
endgroup

group "docs"
# Links, media, release notes and the dependency register must match the tree (docs/README.md).
python3 scripts/ci/check_docs.py
endgroup

group "colcon build"
colcon build --event-handlers console_cohesion+ desktop_notification-
endgroup

group "colcon test (label != simulator)"
colcon test --ctest-args -LE simulator --event-handlers console_cohesion+ desktop_notification-
endgroup

group "test results"
colcon test-result --verbose
endgroup

echo "CI: all checks passed"
