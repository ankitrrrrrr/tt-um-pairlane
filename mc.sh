#!/bin/bash
set -eu
mkdir -p runs
out=$(mktemp -d "$PWD/runs/mc.XXXXXXXX")
echo "$out"
for dir in src test verif driver scripts docs; do [[ -z $(find "$dir" -type l -print -quit) ]] || exit 1; done
cp -R src verif driver scripts docs "$out/"
mkdir "$out/test"
cp test/*.py test/tb.v test/Makefile "$out/test/"
python3 mcdc.py > "$out/test/monitor.svh"
if [ "$#" = 0 ]; then
 set -- test test_engine test_dft test_conditions test_boundaries test_corners test_gate_extra test_differential test_qualification test_framing test_decisions
fi
for suite in "$@"; do
 echo "$suite"
 (cd "$out/test"; make COCOTB_TEST_MODULES="$suite" COCOTB_RESULTS_FILE="../$suite.xml") >"$out/$suite.log" 2>&1 || { tail -12 "$out/$suite.log"; exit 1; }
 mv "$out/test/tb.fst" "$out/$suite.fst"
done
python3 mcdc.py "$out"
