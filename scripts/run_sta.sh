#!/usr/bin/env bash
# Review LibreLane's routed, SPEF-based timing. Never substitute a synth netlist.
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ $# != 1 || ! "$1" =~ ^cmos5l\.[a-zA-Z0-9]+$ || -L runs || -L runs/$1 ]]; then
  echo 'Usage: scripts/run_sta.sh cmos5l.RUNID' >&2
  exit 2
fi
cd "runs/$1"
shasum -a 256 -c inputs.sha256
python3 - <<'PY'
import json
import math
import re
from pathlib import Path

run = Path("runs/wokwi")
config = json.loads((run / "resolved.json").read_text())
if (config["PDK"] != "ihp-sg13cmos5l" or config["DESIGN_NAME"] != "tt_um_pairlane"
        or config["CLOCK_PORT"] != "clk" or not 0 < config["CLOCK_PERIOD"] <= 1000/60):
    raise SystemExit("Wrong project, PDK or clock target")
stages = list(run.glob("*-openroad-stapostpnr"))
if len(stages) != 1 or not (stages[0] / "state_out.json").exists():
    raise SystemExit("Post-route STA has not completed")
stage = stages[0]
state = json.loads((stage / "state_out.json").read_text())
if not state.get("spef") or not list(run.glob("*-openroad-rcx/**/*.spef")):
    raise SystemExit("No extracted parasitics found")
metrics = state["metrics"]
print((stage / "summary.rpt").read_text())
expected = {"nom_fast_1p32V_m40C", "nom_slow_1p08V_125C", "nom_typ_1p20V_25C"}
corners = set(config["STA_CORNERS"])
if not expected <= corners:
    raise SystemExit("Missing required CMOS5L corner")
failed = []
# Follow only buffers/inverters from the async ports to first-stage D pins.
# OpenROAD may invert CS and remove the original register names.
nl = (run / "final/nl/tt_um_pairlane.nl.v").read_text()
drivers, flops = {}, {}
for kind, instance, body in re.findall(r"sg13cmos5l_(\w+)\s+(\S+)\s+\(([^;]*)\);", nl):
    pins = dict(re.findall(r"\.(\w+)\(\s*([^\s)]+)\s*\)", body))
    if kind.startswith(("buf_", "inv_")):
        drivers[pins.get("X") or pins.get("Y")] = pins["A"]
    if kind.startswith("df") and "D" in pins:
        flops[instance + "/D"] = pins["D"]

def source(pin):
    net = flops.get(pin)
    seen = set()
    while net is not None and net in drivers and net not in seen:
        seen.add(net)
        net = drivers[net]
    return net

for corner in sorted(corners):
    report = (stage / corner / "checks.rpt").read_text()
    section = report.split("check_setup -verbose")[-1]
    endpoints = re.findall(r"^  (\S+/D)\s*$", section, re.M)
    inputs = {p: source(p) for p in endpoints}
    print(corner, "unconstrained", inputs)
    if (section.count("Warning:") != 1 or "There are 3 unconstrained endpoints." not in section
            or len(endpoints) != 3 or set(inputs.values()) != {f"ui_in[{i}]" for i in range(3)}):
        failed.append(f"{corner}: review check_setup warnings and endpoint sources")
    if metrics["timing__unannotated_net_filtered__count__corner:" + corner] != 0:
        failed.append(f"{corner}: unannotated nets after filtering")
    for rule in ("max_slew", "max_cap"):
        n = metrics["design__" + rule + "_violation__count__corner:" + corner]
        if n:
            print(f"Review {corner} {rule}: {n} violations")
    for check in ("setup", "hold"):
        key = "timing__" + check
        suffix = "__corner:" + corner
        ws = float(metrics[key + "__ws" + suffix])
        tns = float(metrics[key + "__tns" + suffix])
        violations = int(metrics[key + "_vio__count" + suffix])
        if not math.isfinite(ws) or ws < 0 or tns != 0 or violations:
            failed.append(f"{corner} {check}: WS {ws} ns, TNS {tns} ns, {violations} violations")
if failed:
    raise SystemExit("\n".join(failed))
print("Extracted setup and hold clear. Review timing exceptions, DRC, LVS, antenna and precheck separately.")
PY
