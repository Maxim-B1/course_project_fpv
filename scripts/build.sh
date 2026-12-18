#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
# python3 -m: вузли отримають інтерпретатор активного venv, де встановлено pymavlink
python3 -m colcon build --symlink-install 2>/dev/null || colcon build --symlink-install
