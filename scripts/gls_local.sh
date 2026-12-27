#!/usr/bin/env bash
# Same functional models and externally visible tests as the TT gl_test job.
set -euo pipefail
cd "$(dirname "$0")/.."
[[ $# == 1 && "$1" =~ ^cmos5l\.[a-zA-Z0-9]+$ && ! -L runs && ! -L runs/$1 ]] || exit 2
candidate="$PWD/runs/$1"
nl="$candidate/runs/wokwi/final/nl/tt_um_pairlane.nl.v"
[[ -s "$nl" ]] || { echo 'Final gate netlist unavailable' >&2; exit 1; }
version=$(iverilog -V 2>/dev/null | sed -n '1p')
[[ "$version" == *"version 13."* ]] || { echo "Use Icarus 13 for CMOS5L models, found $version" >&2; exit 1; }
out=$(mktemp -d "$candidate/gls.XXXXXXXX")
echo "Gate simulation in $out"
# Preserve the testbench tree shape for Makefile paths. Never include RTL as a DUT.
for path in test verif driver; do
  [[ -z $(find "$path" -type l -print -quit) ]] || exit 1
done
mkdir "$out/test" "$out/src"
cp -R verif driver "$out/"
cp test/*.py test/tb.v test/Makefile "$out/test/"
cp "$nl" "$out/test/gate_level_netlist.v"
export PDK=ihp-sg13cmos5l PDK_ROOT="$candidate/pdk"
cd "$out/test"
shasum -a 256 gate_level_netlist.v > ../netlist.sha256
GATES=yes make 2>&1 | tee ../gls.log
python3 -m cocotb_tools.check_results results.xml
