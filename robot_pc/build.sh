#!/usr/bin/env bash
set -e

cd "$(dirname "$(realpath "$0")")"

source /opt/ros/jazzy/setup.bash
source "$HOME/robot_pc/.venv/bin/activate"

colcon build --base-paths src