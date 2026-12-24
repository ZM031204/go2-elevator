#!/usr/bin/env bash
# 加载机械臂 Python 环境并执行电梯轿内楼层数字键按压 Skill，stdout 仅输出单行 JSON。
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" >/dev/null 2>&1 && pwd)"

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
    "/home/lenovo/miniforge3/envs/rebotarm/bin/python" \
    "/opt/conda/envs/rebotarm/bin/python"; do
    if [ -x "$candidate" ]; then
      echo "$candidate"
      return 0
    fi
  done
  command -v python3
}

PROJECT_ROOT="$(resolve_project_root)" || {
  echo '{"status":"ERROR","message":"go2_arm/ZM project root not found; set REBOT_PROJECT_ROOT"}'
  exit 1
}
PYTHON_BIN="$(resolve_python)" || {
  echo '{"status":"ERROR","message":"Python runtime not found; set REBOT_PYTHON"}'
  exit 1
}

export REBOT_PROJECT_ROOT="$PROJECT_ROOT"
export PYTHONPATH="$PROJECT_ROOT/sdk/reBotArm_control_py:$PROJECT_ROOT${PYTHONPATH:+:$PYTHONPATH}"
cd "$PROJECT_ROOT"
exec "$PYTHON_BIN" -u "$SCRIPT_DIR/press_floor.py" "$@"
