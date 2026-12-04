#!/usr/bin/env bash
set -uo pipefail
F="$RUNNER_TEMP/server.pid"
[ -f "$F" ] || { echo "nothing to stop"; exit 0; }
PID=$(cat "$F")
pkill -P "$PID" 2>/dev/null || true
kill "$PID" 2>/dev/null || true
for _ in $(seq 1 15); do kill -0 "$PID" 2>/dev/null || break; sleep 1; done
kill -9 "$PID" 2>/dev/null || true
pkill -f 'bin/run start' 2>/dev/null || true
sleep 1
if ss -ltnH | awk '{print $4}' | grep -q ':3000$'; then echo "port 3000 is still open"; exit 1; fi
echo "server stopped, port 3000 is closed"
