#!/bin/bash
# Sequential sweep used for the README results table.
HERE=$(cd "$(dirname "$0")" && pwd)
export WALL_SECS=${WALL_SECS:-150}
for cfg in "1000000 1 1000" "1000000 212 200" "1000000 212 1000" "1000000 261 1000" \
           "2000000 261 1000" "115200 212 1000" "115200 261 1000"; do
  "$HERE/run.sh" $cfg
done
# same firmware with the emulated core at 400 MIPS (Renode default is 100) for the CPU-load comparison
for cfg in "1000000 1 1000" "1000000 212 1000"; do MIPS=400 "$HERE/run.sh" $cfg; done
