#!/usr/bin/env bash
# Уся програма експериментів: T1-T4 та T5 з трьома значеннями безпечного відступу.
# scripts/experiments.sh [кількість повторів T5, типово 3]
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
repeats="${1:-3}"
for scenario in T1 T2 T3 T4; do
  scripts/run.sh "$scenario" gui:=false snapshots_dir:="$PWD/results/snapshots/$scenario"
done
for _ in $(seq "$repeats"); do
  for margin in 0.7 0.8 0.9; do
    scripts/run.sh T5 gui:=false safe_distance:="$margin"
  done
done
python3 scripts/analyze.py
