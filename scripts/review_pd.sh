#!/usr/bin/env bash
# Evaluate fresh results for a single run. Collect failure evidence as well.
# CHECK_BIN is the bin directory of the TT precheck venv.
# Use Icarus 13 and the cocotb venv on PATH.
set -euo pipefail
cd "$(dirname "$0")/.."
[[ $# == 1 && "$1" =~ ^cmos5l\.[a-zA-Z0-9]+$ && ! -L runs && ! -L runs/$1 ]] || exit 2
candidate="$PWD/runs/$1"
[[ -x "${CHECK_BIN:?Set CHECK_BIN to the precheck venv bin directory}/python3" ]] || exit 2
out=$(mktemp -d "$candidate/review.XXXXXXXX")
echo "Review results in $out"
failed=0
check() {
    local step=$1 rc=0
    shift
    "$@" >"$out/$step.log" 2>&1 || rc=$?
    printf '%s\t%d\n' "$step" "$rc" | tee -a "$out/status.tsv"
    if ((rc)); then failed=1; tail -8 "$out/$step.log"; fi
}
flow() {
    python3 - "$candidate" <<'PY'
from pathlib import Path
import sys
import json

root = Path(sys.argv[1])
if (root / 'DIAGNOSTIC_ONLY').exists() or (root / 'harden.exit').read_text().strip() != '0':
    sys.exit('A completed successful hardening run is required')
data = json.loads((root / 'runs/wokwi/final/metrics.json').read_text())
required = ['design__lint_error__count', 'route__drc_errors', 'magic__drc_error__count',
            'design__lvs_error__count', 'magic__illegal_overlap__count',
            'design__critical_disconnected_pin__count', 'antenna__violating__nets',
            'antenna__violating__pins']
for key in required:
    print(key, data.get(key, 'missing'))
if any(data.get(key) != 0 for key in required):
    sys.exit('Missing or failing physical checks')
PY
}
check inputs shasum -a 256 -c "$candidate/inputs.sha256"
check flow flow
check sta scripts/run_sta.sh "$1"
check gls scripts/gls_local.sh "$1"
check precheck env PATH="$CHECK_BIN:$PATH" scripts/precheck_local.sh "$1"
python3 scripts/collect_pd.py "$1" || failed=1
if ((failed)); then echo 'Candidate failed review. Inspect the logs.' >&2; exit 1; fi
echo 'Local checks passed. Inspect electrical reports and verify the hosted submission separately.'
