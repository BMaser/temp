#!/usr/bin/env bash
set -euo pipefail
REF=$(tr -d ' \r\n' < "$GITHUB_WORKSPACE/scripts/fork_ref.txt")
cd "$RUNNER_TEMP"
git clone --quiet --depth 1 --branch "$REF" https://github.com/BMaser/Flowise.git src
cd src
echo "fork branch: $REF, commit: $(git log -1 --format='%H %cI')"
npm install -g pnpm@10.26.0 > /dev/null 2>&1
echo "node $(node -v), pnpm $(pnpm -v)"
SECONDS=0
pnpm install --frozen-lockfile > "$RUNNER_TEMP/pnpm.log" 2>&1 || { echo "pnpm install failed after ${SECONDS}s"; tail -n 60 "$RUNNER_TEMP/pnpm.log"; exit 1; }
echo "dependencies installed in ${SECONDS}s"
SECONDS=0
pnpm build > "$RUNNER_TEMP/build.log" 2>&1 || { echo "build failed after ${SECONDS}s"; grep -n -i -E 'error|failed' "$RUNNER_TEMP/build.log" | head -60; tail -n 40 "$RUNNER_TEMP/build.log"; exit 1; }
echo "built in ${SECONDS}s"
tail -n 8 "$RUNNER_TEMP/build.log" | cut -c1-200
