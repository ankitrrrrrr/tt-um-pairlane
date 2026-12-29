#!/usr/bin/env bash
# Separate simulator processes and waveforms, including when one suite fails.
set -euo pipefail
cd "$(dirname "$0")/.."
export PATH="$PWD/.venv/bin:$PATH"
[[ ! -L runs ]] || exit 1
mkdir -p runs
out=$(mktemp -d "$PWD/runs/rtl.XXXXXXXX")
echo "Results in $out"
# Allow only the project inputs needed by the tests. Never traverse the root.
for path in src test verif driver scripts docs; do
  if [[ -n $(find "$path" -type l -print -quit) ]]; then
    echo "Rejecting symbolic link in $path" >&2
    exit 1
  fi
done
mkdir "$out/test"
cp -R src verif driver scripts docs "$out/"
cp test/*.py test/Makefile test/tb.v test/monitor.svh "$out/test/"
cd "$out"
if [[ $# == 0 ]]; then
  set -- test test_engine test_uart test_spi test_i2c test_smbus test_can_prog test_onewire test_dft test_concurrency test_differential test_framing test_live test_pulse test_boundaries test_corners test_qualification test_conditions test_decisions test_gate_extra test_live_pins
fi
status=0
for suite in "$@"; do
  [[ "$suite" =~ ^test[_a-z0-9]*$ ]] || exit 2
  echo "Running $suite"
  if (cd test && make COCOTB_TEST_MODULES="$suite" COCOTB_RESULTS_FILE="../$suite.xml" &&
      python3 -m cocotb_tools.check_results "../$suite.xml") >"$suite.log" 2>&1; then
    grep 'TESTS=' "$suite.log" || true
  else
    tail -30 "$suite.log"
    status=1
  fi
  if [[ -f test/tb.fst ]]; then mv test/tb.fst "$suite.fst"; fi
done
exit "$status"
