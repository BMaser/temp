#!/usr/bin/env bash
set -euo pipefail
cd "$RUNNER_TEMP/src/packages/server"
T=$(ls src/services/sessions/*.test.ts 2>/dev/null || true)
if [ -z "$T" ]; then echo "no sessions service test on this fork branch; skipped"; exit 0; fi
echo "test files: $T"
pnpm exec jest src/services/sessions 2>&1 | tee "$RUNNER_TEMP/jest.log"
