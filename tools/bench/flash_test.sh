#!/usr/bin/env bash
# Build and flash one controller-comparison test (docs/results/RUNBOOK.md).
#
#   tools/bench/flash_test.sh <variant> <test>
#     variant: tuned | pid_noff | p_ff | p_only | runtime
#     test:    forward | turn | wall | maze | compare
#   tools/bench/flash_test.sh runtime compare   (all comparison tests, one per KEY)
#
# Sets CTRL_VARIANT and TEST_MODE in firmware/App/config.h, builds headless with
# STM32CubeIDE, flashes over the ST-Link, and ALWAYS puts config.h back to
# CTRL_TUNED / TEST_MODE_NONE afterwards (also on errors), so a test variant is never
# left in the source tree. The flashed board keeps the test build until reflashed.
#
# Override tool paths with CUBEIDE=..., STM32_PROGRAMMER=..., CUBEIDE_WS=...
set -euo pipefail

usage() { sed -n '2,9p' "$0" | sed 's/^# \{0,1\}//'; exit 2; }
[ $# -eq 2 ] || usage

case "$1" in
    tuned)    VARIANT=CTRL_TUNED ;;
    pid_noff) VARIANT=CTRL_PID_NO_FF ;;
    p_ff)     VARIANT=CTRL_P_FF ;;
    p_only)   VARIANT=CTRL_P_ONLY ;;
    runtime)  VARIANT=CTRL_RUNTIME ;;
    *) echo "unknown variant '$1'"; usage ;;
esac
case "$2" in
    forward) MODE=TEST_MODE_MOTION_FORWARD ;;
    turn)    MODE=TEST_MODE_MOTION_TURN ;;
    wall)    MODE=TEST_MODE_WALL_CENTER ;;
    maze)    MODE=TEST_MODE_NONE ;;
    compare) MODE=TEST_MODE_CTRL_COMPARE ;;
    *) echo "unknown test '$2'"; usage ;;
esac
if [ "$MODE" = TEST_MODE_NONE ] && [ "$VARIANT" != CTRL_TUNED ]; then
    echo "the maze program only runs with the tuned controller"; exit 2
fi
if [ "$MODE" = TEST_MODE_CTRL_COMPARE ] && [ "$VARIANT" != CTRL_RUNTIME ]; then
    echo "the compare sequence needs the 'runtime' variant"; exit 2
fi

ROOT=$(cd "$(dirname "$0")/../.." && pwd)
FW="$ROOT/firmware"
CFG="$FW/App/config.h"
IDE=${CUBEIDE:-/opt/st/stm32cubeide_2.2.0/stm32cubeide}
PROG=${STM32_PROGRAMMER:-$(ls -d /opt/st/stm32cubeide_2.2.0/plugins/com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.linux64_*/tools/bin/STM32_Programmer_CLI 2>/dev/null | head -1)}
WS=${CUBEIDE_WS:-$HOME/.cache/micromouse-cubeide-ws}

set_cfg() {
    sed -i -E "s/^(#define CTRL_VARIANT +)CTRL_[A-Z_]+$/\1$1/" "$CFG"
    sed -i -E "s/^(#define TEST_MODE +)TEST_MODE_[A-Z_]+$/\1$2/" "$CFG"
}
restore() { set_cfg CTRL_TUNED TEST_MODE_NONE; }
trap restore EXIT

set_cfg "$VARIANT" "$MODE"
grep -q "^#define CTRL_VARIANT *$VARIANT\$" "$CFG" || { echo "could not set CTRL_VARIANT"; exit 1; }
grep -q "^#define TEST_MODE *$MODE\$" "$CFG" || { echo "could not set TEST_MODE"; exit 1; }
echo "== building $VARIANT / $MODE"

mkdir -p "$WS"
LOG=$(mktemp)
"$IDE" --launcher.suppressErrors -nosplash \
    -application org.eclipse.cdt.managedbuilder.core.headlessbuild \
    -data "$WS" -import "$FW" -build firmware/Debug >"$LOG" 2>&1 || true
grep -E "error|warning:" "$LOG" | grep -v "^Build Finished" || true
if ! grep -q "Build Finished. 0 errors" "$LOG"; then
    echo "BUILD FAILED (full log: $LOG)"; exit 1
fi
rm -f "$LOG"

echo "== flashing (if this fails, re-seat the SWD leads and run the script again)"
"$PROG" -c port=SWD freq=950 -w "$FW/Debug/firmware.elf" -v -rst 2>&1 |
    sed 's/\x1b\[[0-9;]*m//g' | grep -E "Error|verified" || true
echo "== flashed: $VARIANT / $MODE  (config.h restored to CTRL_TUNED / TEST_MODE_NONE)"
