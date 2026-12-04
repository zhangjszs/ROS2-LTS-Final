#!/usr/bin/env bash
# #92: same software-only data-plane gate in CI and the full local driver.
# The #91 truth-centerline finish gate remains separate.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="${1:-build/skidpad_closed_loop}"
mkdir -p "$OUT"

run_arm() {
    local name="$1" enable="$2" rc=0 console
    mkdir -p "$OUT/$name" || return 2
    # The existing gate clears *.log inside each arm on startup.
    console="$OUT/$name.console.log"
    env -u BUDGET_SEC -u TARGET_ANGLE_RAD -u LATERAL_MAX -u MAX_V -u TRACK_ID -u TRACKS_DIR \
        -u LOBEPRIOR ENABLE_PLANNER="$enable" \
        bash "$SCRIPT_DIR/skidpad_closed_loop_smoke.sh" "$OUT/$name" >"$console" 2>&1 || rc=$?
    printf '%s\n' "$rc" >"$OUT/$name/exit-code.txt" || return 2
    if [ "$rc" -ne 0 ]; then
        tail -n 12 "$console"
    fi
    return "$rc"
}

run_arm positive 1
rc=0
run_arm planner-disabled 0 || rc=$?
if [ "$rc" -ne 1 ]; then
    echo "FAIL #92: disabled planner must fail the original gate with rc=1 (actual rc=$rc)" >&2
    exit 1
fi

python3 - "$OUT/planner-disabled/skidpad_closed_loop_report.json" "$OUT/planner-disabled.console.log" <<'PY'
import json
import sys
from pathlib import Path

report = json.loads(Path(sys.argv[1]).read_text())
console = Path(sys.argv[2]).read_text()
if not (report["schema"] == "fsac.skidpad_closed_loop_smoke/v1"
        and report["enable_planner"] is False
        and report["raw_path_msgs"] == 0
        and "负样本验证通过：无 skidpad_planner" in console):
    raise SystemExit("FAIL #92: nonzero exit did not prove a missing planner path")
print("PASS #92: positive online closed loop and intended missing-planner negative")
PY
