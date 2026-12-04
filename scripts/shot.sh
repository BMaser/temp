#!/usr/bin/env bash
set -euo pipefail
W="$RUNNER_TEMP/shot"
mkdir -p "$W" "$RUNNER_TEMP/shots"
cd "$W"
echo '{"name":"shot","private":true,"type":"module"}' > package.json
npm install puppeteer-core@24 --no-audit --no-fund --loglevel=error > "$RUNNER_TEMP/shot_npm.log" 2>&1 || { tail -n 30 "$RUNNER_TEMP/shot_npm.log"; exit 1; }
cp "$GITHUB_WORKSPACE"/scripts/*.mjs "$W"/
export CHROME_BIN="$(command -v google-chrome || command -v chromium-browser || command -v chromium)"
echo "browser: $CHROME_BIN $("$CHROME_BIN" --version)"
node step1_shot.mjs http://127.0.0.1:3000/ "$RUNNER_TEMP/shots/step1.png"
if [ -f "$GITHUB_WORKSPACE/scripts/sessions_shot.mjs" ] && [ -f "$GITHUB_WORKSPACE/data/snapshot_anon.json" ]; then
  node sessions_shot.mjs "$GITHUB_WORKSPACE/data/snapshot_anon.json" "$RUNNER_TEMP/shots"
fi
ls -la "$RUNNER_TEMP/shots"
