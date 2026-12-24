#!/usr/bin/env bash
# 检查 arm_press_elevator_floor Skill 的脚本权限与核心 Python/OCR 依赖。
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" >/dev/null 2>&1 && pwd)"
chmod +x "$SCRIPT_DIR"/*.sh "$SCRIPT_DIR"/*.py || true

resolve_project_root() {
  if [ -n "${REBOT_PROJECT_ROOT:-}" ] && [ -d "$REBOT_PROJECT_ROOT/go2_arm/skills" ]; then
    echo "$REBOT_PROJECT_ROOT"
    return 0
  fi
  local candidate
  for candidate in \
    "$(cd "$SCRIPT_DIR/../../.." >/dev/null 2>&1 && pwd)" \
    "$HOME/ZM" \
    "$HOME/zm_arm/go2_arm" \
    "/home/amov/ZM" \
    "/root/ZM"; do
    if [ -d "$candidate/go2_arm/skills" ]; then
      echo "$candidate"
      return 0
    fi
  done
  return 1
}

resolve_python() {
  if [ -n "${REBOT_PYTHON:-}" ] && [ -x "$REBOT_PYTHON" ]; then
    echo "$REBOT_PYTHON"
    return 0
  fi
  local candidate
  for candidate in \
    "$HOME/.local/share/rebotarm-jetson-preview/bin/python" \
    "$HOME/miniforge3/envs/rebotarm/bin/python" \
    "$HOME/miniconda3/envs/rebotarm/bin/python" \
    "/home/lenovo/miniforge3/envs/rebotarm/bin/python"; do
    if [ -x "$candidate" ]; then
      echo "$candidate"
      return 0
    fi
  done
  command -v python3
}

PROJECT_ROOT="$(resolve_project_root)" || {
  echo "arm_press_elevator_floor requires go2_arm/ZM project root (set REBOT_PROJECT_ROOT)" >&2
  exit 1
}
PYTHON_BIN="$(resolve_python)"

PYTHONPATH="$PROJECT_ROOT/sdk/reBotArm_control_py:$PROJECT_ROOT${PYTHONPATH:+:$PYTHONPATH}" "$PYTHON_BIN" -c '
import cv2, numpy, yaml
from go2_arm.go2.stance_lock import Go2StanceLocker
from go2_arm.skills.elevator_runner import run_press_floor
from go2_arm.skills.vision_daemon import VisionDaemonClient
from elevator.panel_261112 import FastPanelPerception
from reBotArm_control_py.controllers import TorqueLimitError
' || {
  echo "arm_press_elevator_floor dependencies check failed" >&2
  exit 1
}

echo "arm_press_elevator_floor dependencies are available ($PYTHON_BIN)"
