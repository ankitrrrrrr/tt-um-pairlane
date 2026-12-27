#!/usr/bin/env bash
# Run from a host environment containing tt/precheck/requirements.txt.
# Only the staged candidate is mounted. Use the same absolute paths for
# host Python and containerized KLayout/Magic.
set -euo pipefail
cd "$(dirname "$0")/.."
[[ $# == 1 && "$1" =~ ^cmos5l\.[a-zA-Z0-9]+$ && ! -L runs && ! -L runs/$1 ]] || exit 2
cd "runs/$1"
export BUILD_ROOT="$PWD" PDK=ihp-sg13cmos5l PDK_ROOT="$PWD/pdk"
views="$PWD/runs/wokwi/final"
gds="$views/gds/tt_um_pairlane.gds"
lef="$views/lef/tt_um_pairlane.lef"
nl="$views/nl/tt_um_pairlane.nl.v"
for file in "$gds" "$lef" "$nl"; do
  [[ -s "$file" ]] || { echo "Missing or empty view: $file" >&2; exit 1; }
done
grep -Eq '^MACRO[[:space:]]+tt_um_pairlane([[:space:]]|$)' "$lef" &&
  grep -Eq '^END[[:space:]]+LIBRARY' "$lef" || { echo "Incomplete LEF" >&2; exit 1; }
out=$(mktemp -d "$PWD/precheck.XXXXXXXX")
echo "Precheck results in $out"
# The TT checker expects co-located GDS, LEF and unpowered Verilog.
mkdir -p "$out/bin"
cp "$gds" "$out/tt_um_pairlane.gds"
cp "$lef" "$out/"
cp "$nl" "$out/tt_um_pairlane.v"
gds="$out/tt_um_pairlane.gds"
(
  cd "$out"
  shasum -a 256 tt_um_pairlane.{gds,lef,v} > inputs.sha256
)
cat > "$out/bin/klayout" <<'WRAPPER'
#!/usr/bin/env bash
exec docker run --rm --network none -v "$BUILD_ROOT:$BUILD_ROOT" -w "$PWD" \
  -e PDK_ROOT -e PDK -e QT_QPA_PLATFORM=offscreen ghcr.io/librelane/librelane:3.1.0 "${0##*/}" "$@"
WRAPPER
chmod +x "$out/bin/klayout"
cp "$out/bin/klayout" "$out/bin/magic"
export PATH="$out/bin:$PATH"
# Each invocation gets a fresh reports tree, including retries after failure.
mkdir -p "$out/check/reports" "$out/tech/$PDK"
cp -R tt/precheck/*.py tt/precheck/*.tcl tt/precheck/tech-files "$out/check/"
cp -R "tt/tech/$PDK/def" "$out/tech/$PDK/"
cd "$out/check"
trap 'cp -R reports "$out/"' EXIT
python3 precheck.py --tech "$PDK" --gds "$gds" 2>&1 | tee "$out/precheck.log"
