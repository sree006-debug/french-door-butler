#!/usr/bin/env bash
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
# M0 environment audit -- READ-ONLY
#
# What it does : collects facts about the OS, GPU, ROS 2, Gazebo, Nav2 and the
#                existing ROS workspaces, and simulates (dry-runs) the one apt
#                install the project may need.
# What it never does : install, remove, build, source a workspace, edit a
#                file, or write inside any workspace. `apt-get -s` is a pure
#                simulation and git is run with --no-optional-locks so it
#                cannot even refresh an index file.
# Only output  : one report file (default: ~/goat_m0_audit_<timestamp>.txt)
#
# Usage        : bash tools/m0_audit.sh [report_path]
# =============================================================================
set -u

REPORT="${1:-$HOME/goat_m0_audit_$(date +%Y%m%d_%H%M%S).txt}"
PLANNED_WS="$HOME/goat_butler_ws"
PLANNED_PKGS="butler_interfaces butler_robot butler_sim"

section() { printf '\n===== %s =====\n' "$1"; }
# run "<command string>" : echo the command, run it, never abort the audit
run() {
  printf '$ %s\n' "$1"
  bash -c "$1" 2>&1
  local rc=$?
  [ "$rc" -ne 0 ] && printf '(exit %d)\n' "$rc"
  return 0
}
have() { command -v "$1" >/dev/null 2>&1; }

{
  echo "GOAT butler robot -- M0 audit report"
  echo "Generated: $(date -Is)  Host: $(hostname)  User: ${USER:-$(id -un)}"

  section "1. System"
  run "lsb_release -ds"
  run "uname -r -m"
  run "nproc"
  run "free -h | head -2"
  run "df -h \"\$HOME\" | tail -1"

  section "2. GPU / OpenGL (Gazebo Sim rendering, gpu_lidar)"
  run "lspci | grep -iE 'vga|3d|display'"
  if have nvidia-smi; then
    run "nvidia-smi --query-gpu=name,driver_version --format=csv,noheader"
  else
    echo "nvidia-smi: not found"
  fi
  if have glxinfo; then
    run "glxinfo -B | grep -E 'OpenGL renderer|OpenGL core profile version|direct rendering'"
  else
    echo "glxinfo: not found (package mesa-utils; NOT installed by this script)"
  fi
  echo "XDG_SESSION_TYPE=${XDG_SESSION_TYPE:-unset}  DISPLAY=${DISPLAY:-unset}"

  section "3. ROS environment of the current shell"
  for v in ROS_DISTRO ROS_VERSION ROS_DOMAIN_ID ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION \
           GZ_VERSION IGNITION_VERSION GAZEBO_MODEL_PATH IGN_GAZEBO_RESOURCE_PATH \
           GZ_SIM_RESOURCE_PATH TURTLEBOT3_MODEL; do
    printf '%s=%s\n' "$v" "${!v:-<unset>}"
  done
  echo "--- AMENT_PREFIX_PATH (every overlay currently sourced) ---"
  echo "${AMENT_PREFIX_PATH:-<unset>}" | tr ':' '\n'
  echo "--- ~/.bashrc lines that source something (overlays leak into every terminal) ---"
  run "grep -nE '^[[:space:]]*(source|\\.)[[:space:]]' \"\$HOME/.bashrc\""

  section "4. Python and build tooling"
  run "python3 --version; command -v python3"
  run "python3 -c 'import pytest; print(\"pytest\", pytest.__version__)'"
  run "python3 -c 'import yaml; print(\"PyYAML\", yaml.__version__)'"
  run "dpkg -l | grep -E '^ii +(python3-colcon-common-extensions|python3-rosdep|python3-pytest)' | awk '{print \$2, \$3}'"
  if have colcon; then echo "colcon: $(command -v colcon)"; else echo "colcon: not found"; fi
  if have rosdep; then run "rosdep --version"; else echo "rosdep: not found"; fi

  section "5. Gazebo installations"
  if have gazebo; then run "gazebo --version | head -1"; else echo "gazebo (Classic): not found"; fi
  if have ign; then run "ign gazebo --versions"; else echo "ign: not found"; fi
  if have gz; then run "gz sim --versions"; else echo "gz: not found"; fi
  run "dpkg -l | grep -E '^ii +(gazebo[0-9]*|ignition-fortress|libignition-gazebo6|gz-harmonic|gz-sim[0-9]+)[ :]' | awk '{print \$2, \$3}'"

  section "6. ROS 2 Humble packages relevant to this project"
  run "dpkg -l | grep -E '^ii +ros-humble-(ros-gz|ros-ign|gz-|ign-|navigation2|nav2-bringup|nav2-msgs|nav2-simple-commander|slam-toolbox|turtlebot3-description|turtlebot3-navigation2|turtlebot3-gazebo|turtlebot4|robot-state-publisher|xacro|launch-testing|launch-pytest|rviz2|std-srvs|visualization-msgs)' | awk '{print \$2, \$3}'"
  if have ros2; then
    for p in ros_gz_sim ros_gz_bridge nav2_bringup nav2_msgs turtlebot3_description \
             launch_testing launch_testing_ament_cmake launch_pytest std_srvs visualization_msgs; do
      printf '%-28s ' "$p"
      ros2 pkg prefix "$p" 2>/dev/null || echo "NOT FOUND"
    done
    echo "--- interface check ---"
    run "ros2 interface show nav2_msgs/action/NavigateToPose | grep -E '^[a-z#]' "
  else
    echo "ros2: not found in this shell (source /opt/ros/humble/setup.bash first, then re-run)"
  fi

  section "7. apt DRY-RUN (simulation only, nothing is installed or removed)"
  for pkgs in "ros-humble-ros-gz-sim ros-humble-ros-gz-bridge" "ros-humble-ros-gz"; do
    echo "--- would: apt-get install $pkgs ---"
    run "apt-cache policy $pkgs | grep -E '^[a-z]|Installed|Candidate'"
    sim="$(apt-get -s install $pkgs 2>&1)"
    printf 'to install (Inst): %s   to remove (Remv): %s\n' \
      "$(grep -c '^Inst' <<<"$sim")" "$(grep -c '^Remv' <<<"$sim")"
    echo "Remv lines (MUST be empty):"
    grep '^Remv' <<<"$sim" || echo "  <none>"
    echo "Inst lines (first 40):"
    grep '^Inst' <<<"$sim" | head -40 || true
    grep -E 'already the newest|E: ' <<<"$sim" || true
  done

  section "8. Existing ROS workspaces (read-only inspection)"
  for ws in "$HOME"/*_ws; do
    [ -d "$ws" ] || continue
    echo "--- $ws ---"
    printf 'build/:%s install/:%s log/:%s src/:%s\n' \
      "$([ -d "$ws/build" ] && echo yes || echo no)" "$([ -d "$ws/install" ] && echo yes || echo no)" \
      "$([ -d "$ws/log" ] && echo yes || echo no)" "$([ -d "$ws/src" ] && echo yes || echo no)"
    case ":${AMENT_PREFIX_PATH:-}:" in *"$ws/install"*) echo "!! this workspace is SOURCED in the current shell";; esac
    if [ -d "$ws/src" ]; then
      echo "packages:"
      find "$ws/src" -maxdepth 4 -name package.xml -not -path '*/.git/*' 2>/dev/null \
        | while read -r px; do
            n="$(grep -oPm1 '(?<=<name>)[^<]+' "$px")"
            printf '  %-32s %s\n' "$n" "${px#"$ws"/src/}"
          done
      for g in "$ws/src"/*/; do
        [ -d "$g/.git" ] || continue
        printf '  git %s: branch=%s, uncommitted files=%s\n' "$(basename "$g")" \
          "$(git --no-optional-locks -C "$g" rev-parse --abbrev-ref HEAD 2>/dev/null)" \
          "$(git --no-optional-locks -C "$g" status --porcelain 2>/dev/null | wc -l)"
      done
    fi
  done

  section "9. ~/goat_ws in detail (pre-existing; will NOT be used or modified)"
  if [ -d "$HOME/goat_ws" ]; then
    run "find \"\$HOME/goat_ws\" -maxdepth 3 -not -path '*/.git/*' -not -path '*/build/*' -not -path '*/install/*' -not -path '*/log/*' | head -80"
  else
    echo "$HOME/goat_ws does not exist"
  fi

  section "10. Package-name collisions with the planned packages"
  for p in $PLANNED_PKGS; do
    hits="$(find "$HOME" -maxdepth 6 -name package.xml -not -path "$PLANNED_WS/*" -not -path '*/.git/*' \
            -exec grep -l "<name>$p</name>" {} + 2>/dev/null)"
    printf '%-20s %s\n' "$p" "${hits:-no collision}"
  done
  echo "planned workspace $PLANNED_WS: $([ -e "$PLANNED_WS" ] && echo EXISTS || echo 'does not exist yet')"

  section "11. Git"
  run "git --version"
  run "git config --global user.name; git config --global user.email"
  if have gh; then run "gh --version | head -1"; else echo "gh: not found"; fi

  echo
  echo "===== end of report ====="
} 2>&1 | tee "$REPORT"

echo
echo "Report written to: $REPORT"
