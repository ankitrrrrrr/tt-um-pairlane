#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
for f in runs src src/pin_map.v verif verif/formal verif/formal/pin_map_spec.v; do
    [[ ! -L "$f" ]] || exit 1
done
mkdir -p runs
out=$(mktemp -d "$PWD/runs/formal.XXXXXXXX")
echo "Pin mapping proof in $out"
shasum -a 256 src/pin_map.v verif/formal/pin_map_spec.v > "$out/inputs.sha256"
yosys -Q -l "$out/pins.log" -p '
  read_verilog -sv src/pin_map.v verif/formal/pin_map_spec.v
  prep -flatten -top pin_map_spec
  check -assert
  sat -verify -prove match 1 -show-inputs
' | tail -18
