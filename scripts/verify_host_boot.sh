#!/usr/bin/env bash
# Build this checkout on the Linux box and boot manager until UI stays up.
# Usage: ./scripts/verify_host_boot.sh [--skip-build]
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

SKIP_BUILD=0
if [[ "${1:-}" == "--skip-build" ]]; then
  SKIP_BUILD=1
fi

export PYTHONPATH="$ROOT${PYTHONPATH:+:$PYTHONPATH}"
export NOBOARD=1
export FAKEUPLOAD=1
# Software GL so xvfb does not need a real GPU context.
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"

if [[ "$SKIP_BUILD" -eq 0 ]]; then
  echo "==> uv sync --extra tools"
  uv sync --extra tools
  echo "==> scons --minimal"
  uv run --extra tools scons --minimal
fi

echo "==> boot manager until UI"
run_gui() {
  if [[ -z "${DISPLAY:-}" ]]; then
    xvfb-run -a -s "-screen 0 1920x1080x24" uv run --extra tools python "$@"
  else
    uv run --extra tools python "$@"
  fi
}

run_gui "$ROOT/scripts/verify_host_boot.py"

# Offroad boot never draws the onroad screen: replay a real drive through it (Dec 1 2026 segfault).
# xvfb + software GL sometimes segfaults inside init_window itself, so retry only when the window never came up.
echo "==> onroad UI replay"
for attempt in 1 2 3 4 5; do
  log="$(mktemp)"
  set +e
  run_gui "$ROOT/scripts/verify_host_onroad.py" 2>&1 | tee "$log" | grep -E "^==>|Traceback|Error|Fatal"
  rc=${PIPESTATUS[0]}
  set -e
  if [[ $rc -eq 0 ]]; then rm -f "$log"; exit 0; fi
  if grep -q "^==> window up" "$log"; then
    echo "verify_host_onroad failed (rc=$rc), full output: $log" >&2
    exit "$rc"
  fi
  rm -f "$log"
  echo "    window setup crashed (rc=$rc, xvfb), retry $attempt"
done
exit 1
