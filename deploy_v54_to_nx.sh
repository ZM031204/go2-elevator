#!/usr/bin/env bash
# Targeted, safe V5.4 deployment script to Jetson Orin NX.
# - NEVER uses `rsync --delete` against ~/ZM/ (preserves all models, weights, backups).
# - NEVER touches ~/rebot_grasp/ or ~/.local/bin/rebot-run.
# - Backs up V5.3 go2_console and planner files before updating.
# - Rebuilds ONLY `m20_navigation_dog_fidelity_v04` inside ros2_foxy container.
# - Runs read-only / localhost-219 regression checks (ZERO physical robot/arm motion).
#
# Usage:
#   bash /home/lenovo/zm_arm/go2_elevator_v54/deploy_v54_to_nx.sh [NX_IP]
# Example:
#   bash /home/lenovo/zm_arm/go2_elevator_v54/deploy_v54_to_nx.sh 172.101.2.225
#   bash /home/lenovo/zm_arm/go2_elevator_v54/deploy_v54_to_nx.sh 10.60.116.195

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
NX_IP="${1:-172.101.2.225}"
NX_USER="${NX_USER:-amov}"
TARGET="${NX_USER}@${NX_IP}"
V54_DIR="${V54_DIR:-${SCRIPT_DIR}}"
if [[ -z "${ARM_DIR:-}" ]]; then
  if [[ -d "${SCRIPT_DIR}/zm_patch/go2_arm" ]]; then
    ARM_DIR="${SCRIPT_DIR}/zm_patch"
  else
    ARM_DIR="/home/lenovo/zm_arm/go2_arm"
  fi
fi
PLANNER_SRC="/home/amov/ros2_foxy_ws/src/nav_planning/src/m20_navigation_dog_fidelity_v044"
RELOC_YAML="/home/amov/ros2_foxy_ws/src/nav_localization/src/superlio_localization/src/superlio_localization/config/relocation_m20pro.yaml"
STAMP="$(date +%Y%m%d_%H%M%S)"
SSH_OPTS=(-o ConnectTimeout=6 -o StrictHostKeyChecking=accept-new)

run_ssh() {
  if [[ -n "${NX_PASS:-}" ]] && command -v sshpass >/dev/null 2>&1; then
    sshpass -p "${NX_PASS}" ssh "${SSH_OPTS[@]}" "$@"
  else
    ssh "${SSH_OPTS[@]}" "$@"
  fi
}

run_scp() {
  if [[ -n "${NX_PASS:-}" ]] && command -v sshpass >/dev/null 2>&1; then
    sshpass -p "${NX_PASS}" scp "${SSH_OPTS[@]}" "$@"
  else
    scp "${SSH_OPTS[@]}" "$@"
  fi
}

echo "=== [1/5] Checking SSH reachability to ${TARGET} ==="
run_ssh "${TARGET}" "hostname && uname -m && docker inspect -f '{{.State.Running}}' ros2_foxy"

echo "=== [2/5] Backing up V5.3 snapshots on NX ==="
run_ssh "${TARGET}" "
set -e
cp -a /home/amov/ros2_foxy_ws/config/go2_console /home/amov/ros2_foxy_ws/config/go2_console_v53_backup_${STAMP}
mkdir -p /home/amov/ZM/.backups_v53_${STAMP}
cp -a /home/amov/ZM/go2_arm/go2/stance_lock.py \
      /home/amov/ZM/go2_arm/skills/vision_daemon.py \
      /home/amov/ZM/go2_arm/skills/elevator_runner.py \
      /home/amov/ZM/elevator/panel_261112.py \
      /home/amov/ZM/config/261105_my_elevator.yaml \
      /home/amov/ZM/.backups_v53_${STAMP}/ 2>/dev/null || true
cp -a ${PLANNER_SRC}/config/dog_navigation_v04_m20pro.yaml \
      ${PLANNER_SRC}/include/m20_local_planner_ros2_dog_v03/planner_config.hpp \
      ${PLANNER_SRC}/src/dwa_planner.cpp \
      ${RELOC_YAML} \
      /home/amov/ZM/.backups_v53_${STAMP}/ 2>/dev/null || true
echo 'Backups created with timestamp ${STAMP}'
"

echo "=== [3/5] Syncing V5.4 go2_console, navigation planner & default start pose ==="
run_scp \
  "${V54_DIR}/go2_console/host.py" \
  "${V54_DIR}/go2_console/stack.py" \
  "${V54_DIR}/go2_console/door.py" \
  "${V54_DIR}/go2_console/ros_ops.py" \
  "${V54_DIR}/go2_console/policy.py" \
  "${V54_DIR}/go2_console/mission.json" \
  "${V54_DIR}/go2_console/VERSION.txt" \
  "${V54_DIR}/go2_console/CHANGELOG.md" \
  "${V54_DIR}/go2_console/使用说明.md" \
  "${V54_DIR}/go2_console/test_arm.py" \
  "${V54_DIR}/go2_console/test_policy.py" \
  "${V54_DIR}/go2_console/test_door.py" \
  "${V54_DIR}/go2_console/test_direct_move_local.py" \
  "${V54_DIR}/go2_console/test_ros_sequence.py" \
  "${TARGET}:/home/amov/ros2_foxy_ws/config/go2_console/"

run_scp \
  "${V54_DIR}/navigation_changes/m20_navigation_dog_fidelity_v04/config/dog_navigation_v04_m20pro.yaml" \
  "${TARGET}:${PLANNER_SRC}/config/dog_navigation_v04_m20pro.yaml"

run_scp \
  "${V54_DIR}/navigation_changes/m20_navigation_dog_fidelity_v04/include/m20_local_planner_ros2_dog_v03/planner_config.hpp" \
  "${TARGET}:${PLANNER_SRC}/include/m20_local_planner_ros2_dog_v03/planner_config.hpp"

run_scp \
  "${V54_DIR}/navigation_changes/m20_navigation_dog_fidelity_v04/src/dwa_planner.cpp" \
  "${TARGET}:${PLANNER_SRC}/src/dwa_planner.cpp"

run_scp \
  "${V54_DIR}/navigation_changes/relocation_m20pro.yaml" \
  "${TARGET}:${RELOC_YAML}"

echo "=== [4/5] Syncing V5.4 arm skills & live preview (targeted files only, NO --delete) ==="
run_ssh "${TARGET}" "mkdir -p /home/amov/ZM/go2_arm/go2 /home/amov/ZM/go2_arm/skills /home/amov/ZM/scripts /home/amov/.local/bin"

run_scp "${ARM_DIR}/go2_arm/go2/stance_lock.py" "${TARGET}:/home/amov/ZM/go2_arm/go2/stance_lock.py"
run_scp "${ARM_DIR}/go2_arm/skills/preview_stream.py" "${TARGET}:/home/amov/ZM/go2_arm/skills/preview_stream.py"
run_scp "${ARM_DIR}/go2_arm/skills/floor_recorder.py" "${TARGET}:/home/amov/ZM/go2_arm/skills/floor_recorder.py"
run_scp "${ARM_DIR}/go2_arm/skills/vision_daemon.py" "${TARGET}:/home/amov/ZM/go2_arm/skills/vision_daemon.py"
run_scp "${ARM_DIR}/go2_arm/skills/elevator_runner.py" "${TARGET}:/home/amov/ZM/go2_arm/skills/elevator_runner.py"
run_scp "${ARM_DIR}/skills/arm_press_elevator_call/scripts/press_call.py" "${TARGET}:/home/amov/ZM/skills/arm_press_elevator_call/scripts/press_call.py"
run_scp "${ARM_DIR}/skills/arm_press_elevator_call/SKILL.md" "${TARGET}:/home/amov/ZM/skills/arm_press_elevator_call/SKILL.md"
run_scp "${ARM_DIR}/skills/arm_press_elevator_floor/scripts/press_floor.py" "${TARGET}:/home/amov/ZM/skills/arm_press_elevator_floor/scripts/press_floor.py"
run_scp "${ARM_DIR}/skills/arm_press_elevator_floor/SKILL.md" "${TARGET}:/home/amov/ZM/skills/arm_press_elevator_floor/SKILL.md"
run_scp "${ARM_DIR}/scripts/rebot_view.py" "${TARGET}:/home/amov/ZM/scripts/rebot_view.py"
run_scp "${ARM_DIR}/scripts/rebot-view" "${TARGET}:/home/amov/ZM/scripts/rebot-view"
run_scp "${ARM_DIR}/config/261105_my_elevator.yaml" "${TARGET}:/home/amov/ZM/config/261105_my_elevator.yaml"
run_scp "${ARM_DIR}/config/261113_my_journey.yaml" "${TARGET}:/home/amov/ZM/config/261113_my_journey.yaml"
run_scp "${ARM_DIR}/elevator/panel_261112.py" "${TARGET}:/home/amov/ZM/elevator/panel_261112.py"
run_scp "${ARM_DIR}/tests/test_elevator_skills.py" "${TARGET}:/home/amov/ZM/tests/test_elevator_skills.py"

echo "=== [5/5] Rebuilding planner in ros2_foxy & running read-only verification ==="
run_ssh "${TARGET}" "
set -euo pipefail
chmod +x /home/amov/ZM/scripts/rebot-view /home/amov/ZM/scripts/rebot_view.py
ln -sf /home/amov/ZM/scripts/rebot-view /home/amov/.local/bin/rebot-view

echo '--- Restarting vision_daemon (if previously running) so new HTTP preview loads ---'
cd /home/amov/ZM
/home/amov/.local/share/rebotarm-jetson-preview/bin/python -m go2_arm.skills.vision_daemon stop >/dev/null 2>&1 || true

echo '--- Building m20_navigation_dog_fidelity_v04 inside ros2_foxy ---'
docker exec ros2_foxy /bin/bash --noprofile --norc -c '
  set -e
  source /opt/ros/foxy/setup.bash
  cd /ros2_ws
  colcon build --symlink-install --packages-select m20_navigation_dog_fidelity_v04
'

echo '--- Running go2_console offline & localhost-219/221 unit tests ---'
docker exec ros2_foxy /bin/bash --noprofile --norc -c '
  set -e
  source /opt/ros/foxy/setup.bash
  cd /ros2_ws/config/go2_console
  python3 -m py_compile host.py ros_ops.py policy.py door.py stack.py
  python3 -m unittest test_policy test_arm test_door -v
  python3 test_direct_move_local.py
  python3 test_ros_sequence.py
'

echo '--- Running ~/ZM offline unit tests & skill --simulate checks ---'
cd /home/amov/ZM
/home/amov/.local/share/rebotarm-jetson-preview/bin/python -m unittest tests/test_elevator_skills.py -v
bash ~/ZM/skills/arm_press_elevator_call/scripts/press_call.sh --direction DOWN --simulate
bash ~/ZM/skills/arm_press_elevator_floor/scripts/press_floor.sh --floor 3 --simulate
~/go2.sh --version
echo '=== V5.4 DEPLOYMENT & VERIFICATION COMPLETE ==='
echo 'Reminder: restart navigation stack via: ~/go2.sh stop && ~/go2.sh start'
echo 'Live Arm Preview: http://${NX_IP}:8090/  (or in MobaXterm X11 SSH tab: rebot-view)'
"
