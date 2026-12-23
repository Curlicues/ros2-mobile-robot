#!/usr/bin/env bash
set -e
pc_dir="$(dirname "$(realpath "$0")")"
source /opt/ros/jazzy/setup.bash
source "$pc_dir/install/local_setup.bash"
export PYTHONPATH="$pc_dir/src/room_navigation:${PYTHONPATH:-}"
exec "$pc_dir/.venv/bin/python" "$pc_dir/src/launchers/launchers/command_demo.py" "$@"
