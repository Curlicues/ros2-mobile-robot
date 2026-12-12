#!/usr/bin/env bash
set -e

cd "$(dirname "$(realpath "$0")")"

source /opt/ros/jazzy/setup.bash
source .venv/bin/activate

python /usr/bin/colcon build --base-paths src "$@"
