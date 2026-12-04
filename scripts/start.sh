#!/usr/bin/env bash
set -euo pipefail
DATA="$RUNNER_TEMP/data"
LOG="$RUNNER_TEMP/server.log"
mkdir -p "$DATA"
unset POSTHOG_PUBLIC_API_KEY
export DATABASE_PATH="$DATA" SECRETKEY_PATH="$DATA" LOG_PATH="$DATA/logs" BLOB_STORAGE_PATH="$DATA/storage"
cd "$RUNNER_TEMP/src/packages/server/bin"
nohup ./run start > "$LOG" 2>&1 &
echo $! > "$RUNNER_TEMP/server.pid"
PID=$(cat "$RUNNER_TEMP/server.pid")
ok=0
for i in $(seq 1 90); do
  kill -0 "$PID" 2>/dev/null || { echo "the server stopped early"; break; }
  if [ "$(curl -s -m 5 -o /dev/null -w '%{http_code}' http://127.0.0.1:3000/api/v1/ping || true)" = 200 ]; then ok=1; break; fi
  sleep 2
done
[ "$ok" = 1 ] || { grep -v -i -E 'secret|passw|token|key' "$LOG" | tail -n 60 || true; echo "no answer on 127.0.0.1:3000"; exit 1; }
echo "the BUILT FORK answers after about $((i * 2))s; ping: $(curl -s -m 5 http://127.0.0.1:3000/api/v1/ping); version: $(curl -s -m 5 http://127.0.0.1:3000/api/v1/version || true)"
ss -ltnp | grep -E "State|:3000" || true
BAD=$(ss -ltnpH | grep -E ":3000 " | awk '{print $4}' | grep -v -E '^127\.0\.0\.1:' || true)
if [ -n "$BAD" ]; then echo "unexpected listening address: $BAD"; bash "$GITHUB_WORKSPACE/scripts/stop.sh"; exit 1; fi
