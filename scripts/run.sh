#!/usr/bin/env bash
# Запуск місії: scripts/run.sh [T1|T2|T3|T4|T5] [аргументи launch, напр. gui:=false rviz:=true safe_distance:=0.9]
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
scenario="${1:-T2}"
shift || true
source /opt/ros/jazzy/setup.bash
[ -f install/setup.bash ] || { echo "Спершу виконайте scripts/build.sh"; exit 1; }
source install/setup.bash
mkdir -p results
if [ -f .run.pid ] && kill -0 "$(cat .run.pid)" 2>/dev/null; then
  echo "Система вже запущена. Дочекайтеся завершення або виконайте scripts/stop.sh"; exit 1
fi
# Окрема сесія процесів, щоб scripts/stop.sh зупинив лише цю систему
setsid ros2 launch uav_mission mission.launch.py scenario:="$scenario" results_dir:="$PWD/results" "$@" &
echo $! > .run.pid
trap 'scripts/stop.sh' INT TERM
wait $! || true
rm -f .run.pid
for argument in "$@"; do
  case "$argument" in results_dir:=*) results="${argument#results_dir:=}" ;; esac
done
tail -n 1 "${results:-results}/experiments.csv"
