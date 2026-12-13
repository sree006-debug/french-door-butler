# shellcheck shell=bash
# Copyright 2026 Sreekeerthi M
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
# =============================================================================
# Source (do not execute) from a NEW terminal:
#     source ~/goat_butler_ws/src/french-door-butler/tools/setup_env.sh
#
# Sources ROS 2 Humble and, if built, this workspace -- nothing else.
# It edits no files. It warns when other overlays are already sourced (e.g. by
# ~/.bashrc), because packages from them could shadow ours.
# =============================================================================

if [ "${BASH_SOURCE[0]}" = "$0" ]; then
  echo "Please 'source' this file instead of executing it." >&2
  exit 1
fi

_ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"   # repo is <ws>/src/<repo>

# Warn about foreign overlays already in this shell
_foreign="$(printf '%s\n' "${AMENT_PREFIX_PATH:-}" | tr ':' '\n' \
            | grep -v -e '^$' -e '^/opt/ros/humble' -e "^$_ws/install")"
if [ -n "$_foreign" ]; then
  echo "WARNING: other workspaces are already sourced in this shell:" >&2
  printf '%s\n' "$_foreign" | sed 's/^/  /' >&2
  echo "  Their packages may shadow ours. Use a NEW terminal in which only Humble" >&2
  echo "  is sourced. (Usual cause: 'source <ws>/install/setup.bash' lines in" >&2
  echo "  ~/.bashrc. A child 'bash --norc' does not help: it inherits them." >&2
  echo "  This script never edits ~/.bashrc.)" >&2
fi

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [ -f "$_ws/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$_ws/install/setup.bash"
  echo "Sourced ROS 2 Humble + workspace $_ws"
else
  echo "Sourced ROS 2 Humble (workspace $_ws not built yet)"
fi
unset _ws _foreign
