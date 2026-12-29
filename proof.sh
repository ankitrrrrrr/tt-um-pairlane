#!/bin/bash
set -euo pipefail
mkdir -p runs
out=$(mktemp -d runs/props.XXXXXXXX)
echo "$out"
for goal in reset step stopped; do
 case $goal in
 reset) args="-set rst_n 0 -prove valid 1";;
 step) args="-set-at 1 valid 1 -prove-skip 1 -prove valid 1";;
 stopped) args="-set rst_n 1 -set run 0 -set pc_we 0 -set tx_push 0 -set rx_pop 0 -set clr_ov 0 -set clr_uf 0 -prove-skip 1 -prove hold 1";;
 esac
 yosys -Q -p "read_verilog -formal -sv -Isrc src/lane.v verif/formal/lane_properties.v; prep -flatten -top properties; async2sync; memory_map; opt; check -assert; sat -verify -seq 2 $args" > "$out/$goal.log"
 grep SUCCESS "$out/$goal.log"
done
