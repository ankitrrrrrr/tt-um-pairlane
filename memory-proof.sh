#!/bin/bash
set -euo pipefail
mkdir -p runs
out=$(mktemp -d runs/imem.XXXXXXXX)
echo "$out"
for goal in clear independent; do
 if [[ $goal == clear ]]; then args="-set rst_n 0 -prove zero 1"; else args="-set rst_n 1 -prove match 1"; fi
 yosys -Q -p "read_verilog -formal -sv src/imem.v verif/formal/imem_properties.v; prep -top imem_properties -flatten; async2sync; memory_map; opt; check -assert; sat -verify -seq 3 -prove-skip 1 $args" > "$out/$goal.log"
 grep SUCCESS "$out/$goal.log"
done
