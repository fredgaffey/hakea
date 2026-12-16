#!/bin/bash
# Usage: [WALL_SECS=300] run.sh BAUD RATE_HZ ESC_DELAY_US
# Uses the ArduPilot Renode harness (Tools/renode from ardupilot-rovercopter, copied into the build tree).
# Builds MatekH743-renode with the Lua link script patched for BAUD/RATE, then runs it in Renode
# with a fake ESC on UART4 and a pymavlink listener on UART7 (telem1).
set +e
export PYTHONPATH="$(cd "$(dirname "$0")/../../.." && pwd)/fc_build/pylib${PYTHONPATH:+:$PYTHONPATH}"
BAUD=${1:-1000000}; RATE=${2:-212}; DELAY=${3:-20}; 
HERE=$(cd "$(dirname "$0")" && pwd)
WT=$(cd "$HERE/../../.." && pwd)
AP=$WT/fc_build/ardupilot
HW=$AP/libraries/AP_HAL_ChibiOS/hwdef/MatekH743-renode
RENODE=${RENODE:-$(ls -d ~/.cache/ardupilot/renode/linux-x64-*/renode_1.16.1*/ | head -1)renode}
OUT=$WT/fc_build/runs/b${BAUD}_r${RATE}_d${DELAY}${MIPS:+_mips$MIPS}; mkdir -p "$OUT"
UPORT=$((20000 + RANDOM % 20000)); MPORT=$((UPORT + 1))
PERIOD=$((1000000 / RATE))
cp "$HERE/hwdef.dat" "$HERE/hwdef-bl.dat" "$HW/"; cp "$HERE/defaults.parm" "$HW/defaults.parm"
sed -e "s/^local BAUD .*/local BAUD      = $BAUD/" -e "s/^local PERIOD_US .*/local PERIOD_US = $PERIOD/" \
    "$HERE/fc_esc_link.lua" > "$HW/fc_esc_link.lua"
(cd "$AP" && ./waf configure --board MatekH743-renode > "$OUT/configure.log" 2>&1 && ./waf copter > "$OUT/build.log" 2>&1) || { echo build failed; tail "$OUT/build.log"; exit 1; }
{ echo "esc_delay_us = $DELAY"; echo "esc_stats_path = r'$OUT/esc_stats.txt'"; cat "$HERE/fake_esc.py"; } > "$OUT/fake_esc_run.py"
cd "$AP"
python3 Tools/renode/run.py MatekH743-renode --unthrottled --state-dir "$OUT/state" --uart-port $UPORT \
    --port $MPORT --renode "$RENODE" --exec "python \"execfile(r'$OUT/fake_esc_run.py')\"" ${MIPS:+--exec "sysbus.cpu PerformanceInMips $MIPS"} \
    > "$OUT/renode.log" 2>&1 & RPID=$!
START=$(date +%s)
python3 "$HERE/mav_listen.py" $UPORT "$OUT/mav.txt" ${WALL_SECS:-300} || true
kill $RPID 2>/dev/null; pkill -f -- "renode .*-P $MPORT " 2>/dev/null; sleep 3
echo "wall_seconds=$(( $(date +%s) - START )) " > "$OUT/timing.txt"
echo "$OUT"
# extract dataflash logs from the emulated SD card and summarise them
mkdir -p "$OUT/logs"
python3 "$AP/Tools/renode/extract_logs.py" --output-dir "$OUT/logs" "$OUT/state/sdcard.img" > /dev/null 2>&1 || echo "log extraction failed"
{ echo "baud=$BAUD rate=$RATE esc_delay_us=$DELAY"; cat "$OUT/timing.txt"; tail -1 "$OUT/esc_stats.txt";
  for f in "$OUT"/logs/*.BIN; do PYTHONPATH= python3 "$HERE/analyse_log.py" "$f"; done; } > "$OUT/summary.txt" 2>&1
cat "$OUT/summary.txt"
