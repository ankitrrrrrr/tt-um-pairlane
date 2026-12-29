#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p runs
: "${GATE_NETLIST:?Set GATE_NETLIST to the absolute path of the a6ff3c5 gate netlist}"
if [[ $# == 0 ]]; then set -- test test_engine test_spi test_can_prog test_onewire test_concurrency test_gate_extra test_live_pins; fi
export PDK=ihp-sg13cmos5l
: "${PDK_ROOT:?Set PDK_ROOT to the directory containing ihp-sg13cmos5l}"
export PDK_ROOT
iverilog -V 2>/dev/null | sed -n '1p' | grep -q 'version 13\.' || { echo 'Select Icarus 13 on PATH'; exit 1; }
out=$(mktemp -d "$PWD/runs/gates.XXXXXXXX")
echo "$out"
mkdir "$out/test" "$out/src"
for p in verif driver test; do [[ -z $(find "$p" -type l -print -quit) ]] || exit 1; done
cp -R driver verif "$out/"
cp test/*.py test/Makefile test/tb.v test/monitor.svh "$out/test/"
cp "$GATE_NETLIST" "$out/test/gate_level_netlist.v"
echo 'a59493354a71538174634cb0e7dd11a4acc7dc53fd967ec30cecbb9fcd973023  gate_level_netlist.v' > "$out/netlist.sha256"
cd "$out/test"
shasum -a 256 -c ../netlist.sha256
sed 's/\$dumpvars(0, tb)/$dumpvars(1, tb)/' tb.v > pins.v
mv pins.v tb.v
export GATES=yes
iverilog -V > ../version.log 2>&1
shasum -a 256 "$PDK_ROOT/$PDK"/libs.ref/sg13cmos5l_stdcell/verilog/sg13cmos5l_{udp,stdcell}.v > ../models.sha256
for suite in "$@"; do
 echo "$suite"
 make COCOTB_TEST_MODULES="$suite" COCOTB_RESULTS_FILE="../$suite.xml" > "../$suite.log" 2>&1 || { tail -15 "../$suite.log"; exit 1; }
 python3 -m cocotb_tools.check_results "../$suite.xml"
 grep TESTS= "../$suite.log"
 mv tb.fst "../$suite.fst"
done
