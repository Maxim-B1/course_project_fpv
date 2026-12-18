#!/usr/bin/env bash
# Модульні тести та покриття власного коду; симулятор не потрібен
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../src/uav_mission"
source /opt/ros/jazzy/setup.bash
python3 -m pytest test -q -p no:cacheprovider --cov=uav_mission --cov-report=term-missing "$@"
