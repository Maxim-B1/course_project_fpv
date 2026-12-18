#!/usr/bin/env bash
# Зупиняє систему, запущену через scripts/run.sh
cd "$(dirname "${BASH_SOURCE[0]}")/.."
[ -f .run.pid ] || { echo "Система не запущена"; exit 0; }
pid="$(cat .run.pid)"
kill -INT -- "-$pid" 2>/dev/null
for _ in $(seq 20); do kill -0 -- "-$pid" 2>/dev/null || break; sleep 0.5; done
kill -KILL -- "-$pid" 2>/dev/null
rm -f .run.pid
echo "Зупинено"
