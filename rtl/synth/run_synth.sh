#!/usr/bin/env bash
# Synthesise vg_safety_monitor with Yosys.
#  * generic gates (always)
#  * SkyWater SKY130 high-density standard cells (typical corner) when the
#    liberty file is available: set SKY130_LIB or let the script fetch it from
#    OpenROAD-flow-scripts (pinned commit, ~13 MB, not stored in this repo).
set -euo pipefail
cd "$(dirname "$0")"
OUT=reports
mkdir -p "$OUT"

yosys -q -l "$OUT/generic.log" synth_generic.ys
echo "generic synthesis: OK ($(grep -m1 'Number of cells' "$OUT/generic.log" | awk '{print $4}') cells)"

ORFS_COMMIT=0a50d3f18e509052c9fc29a717d82c33e21db406
LIB="${SKY130_LIB:-}"
if [[ -z "$LIB" ]]; then
  LIB=.cache/sky130_fd_sc_hd__tt_025C_1v80.lib
  if [[ ! -f "$LIB" ]]; then
    echo "fetching sky130_fd_sc_hd liberty (OpenROAD-flow-scripts @ ${ORFS_COMMIT:0:10})"
    mkdir -p .cache && rm -rf .cache/orfs
    git clone -q --filter=blob:none --no-checkout https://github.com/The-OpenROAD-Project/OpenROAD-flow-scripts.git .cache/orfs
    git -C .cache/orfs checkout -q "$ORFS_COMMIT" -- flow/platforms/sky130hd/lib/sky130_fd_sc_hd__tt_025C_1v80.lib
    mv .cache/orfs/flow/platforms/sky130hd/lib/sky130_fd_sc_hd__tt_025C_1v80.lib "$LIB"
    rm -rf .cache/orfs
  fi
fi

FLIB=.cache/sky130_hd_tt_filtered.lib
[[ -f "$FLIB" && "$FLIB" -nt "$LIB" ]] || python3 filter_liberty.py "$LIB" "$FLIB"
LIB="$FLIB"

cat > "$OUT/sky130.ys" <<YS
read_verilog -sv ../src/vg_pec15.v ../src/vg_afe_rx.v ../src/vg_window_cmp.v ../src/vg_oc_monitor.v ../src/vg_dev_cusum.v ../src/vg_watchdog.v ../src/vg_safety_monitor.v
synth -top vg_safety_monitor -flatten
dfflibmap -liberty $LIB
abc -liberty $LIB -D 20000
opt_clean
stat -liberty $LIB
YS
yosys -q -l "$OUT/sky130.log" "$OUT/sky130.ys" 2> "$OUT/sky130.stderr"
AREA=$(grep 'Chip area for module' "$OUT/sky130.log" | tail -1 | awk '{print $NF}')
CELLS=$(grep 'Number of cells' "$OUT/sky130.log" | tail -1 | awk '{print $NF}')
FLOPS=$(grep -E '^\s+sky130_fd_sc_hd__(df|edf|sdf)' "$OUT/sky130.log" | awk '{s+=$2} END {print s}')
echo "sky130_fd_sc_hd (tt, 25C, 1.8V): ${CELLS} cells, ${FLOPS} flip-flops, ${AREA} um^2"
printf '{"cells": %s, "flops": %s, "area_um2": %s, "liberty": "sky130_fd_sc_hd__tt_025C_1v80", "clock_target_ns": 20}\n' \
  "$CELLS" "$FLOPS" "$AREA" > "$OUT/summary.json"
