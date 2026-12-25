#!/usr/bin/env bash
# Run this entry point on the NX host, in either SSH or a desktop terminal.
set -euo pipefail
HERE="$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")"
if [[ -f /opt/ros/foxy/setup.bash && -d /ros2_ws ]]; then
  echo "Run the host entry point ~/go2.sh, outside the Docker container." >&2
  exit 2
fi
exec python3 "$HERE/host.py" "$@"
