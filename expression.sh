#!/bin/bash
set -eu
mkdir -p runs
cd test
out=$(mktemp -d "$PWD/../runs/expr.XXXXXXXX")
echo "$out"
run_suite(){
 local suite=$1
 echo "$suite"
 make SIM=verilator BUILD_ARGS=-j4 SIM_BUILD="$out/build" EXTRA_ARGS="" COCOTB_TEST_MODULES="$suite" COCOTB_RESULTS_FILE="$out/$suite.xml" SIM_ARGS="+verilator+coverage+file+$out/$suite.dat" >"$out/$suite.log" 2>&1 || { tail -12 "$out/$suite.log"; return 1; }
 grep TESTS= "$out/$suite.log"
}
export COMPILE_ARGS="--coverage-expr"
run_suite test
run_suite test_uart &
pid=$!
for s in test_engine test_differential test_spi test_concurrency test_dft test_onewire test_i2c test_smbus test_can_prog test_framing test_live test_pulse test_boundaries test_corners test_qualification test_conditions test_decisions test_gate_extra test_live_pins; do
 run_suite "$s"
done
wait "$pid"
cd ..
python3 summarize.py "$out" > "$out/results.md"
python3 conditions.py "$out" > "$out/conditions.txt"
