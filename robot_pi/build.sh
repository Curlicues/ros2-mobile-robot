#!/usr/bin/env bash
set -e

cd "$(dirname "$(realpath "$0")")"

source /opt/ros/jazzy/setup.bash

colcon build --base-paths src \
    --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release