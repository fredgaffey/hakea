#!/bin/bash
# Sequential sweep used for the README results table.
HERE=$(cd "$(dirname "$0")" && pwd)
export WALL_SECS=${WALL_SECS:-150}
for cfg in "1000000 212 1000" "1000000 212 20" "1000000 1 1000" "1000000 261 300" "2000000 261 300" "115200 212 300"; do
  "$HERE/run.sh" $cfg
done
MIPS=400 "$HERE/run.sh" 1000000 212 1000
