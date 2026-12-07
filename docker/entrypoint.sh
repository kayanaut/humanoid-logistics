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
# Container entrypoint: source ROS 2 Jazzy and, if it has been built, the workspace overlay.
# With --source-only it only sources (used from ~/.bashrc) and does not exec anything.

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
if [[ -f "${HL_WS:-/workspaces/humanoid-logistics}/install/setup.bash" ]]; then
  source "${HL_WS:-/workspaces/humanoid-logistics}/install/setup.bash"
fi

if [[ "${1:-}" == "--source-only" ]]; then
  return 0 2>/dev/null || exit 0
fi

exec "$@"
