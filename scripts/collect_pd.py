"""Create a non-overwriting evidence snapshot inside one isolated local build."""
import hashlib
import json
import shutil
import sys
import tempfile
from pathlib import Path

runs = Path(__file__).resolve().parents[1] / "runs"
if len(sys.argv) != 2 or not sys.argv[1].startswith("cmos5l.") or "/" in sys.argv[1]:
    sys.exit("usage: python3 scripts/collect_pd.py cmos5l.RUNID")
root = runs / sys.argv[1]
if runs.is_symlink() or root.is_symlink() or not root.is_dir():
    sys.exit("expected a local runs/cmos5l.* directory")
out = Path(tempfile.mkdtemp(prefix="reports.", dir=root))
patterns = [
    "inputs.sha256", "image.txt", "base-commit.txt", "info.yaml", "harden.log",
    "harden.exit", "DIAGNOSTIC_ONLY", "precheck.*/inputs.sha256", "review.*/status.tsv",
    "review.*/sta.log", "review.*/flow.log", "review.*/inputs.log",
    "src/*.json", "src/*.sdc", "src/*.v", "src/*.vh", "runs/wokwi/*.json",
    "runs/wokwi/*.log", "runs/wokwi/**/*.rpt", "runs/wokwi/**/state_out.json",
    "runs/wokwi/**/runtime.txt", "runs/wokwi/**/resolved.sdc", "runs/wokwi/**/COMMANDS",
    "runs/wokwi/**/reports/*.xml", "runs/wokwi/**/report.yaml", "runs/wokwi/**/*.process_stats.json",
    "runs/wokwi/*/reports/**/*.json", "runs/wokwi/*/reports/**/*.csv",
    "runs/wokwi/*/reports/**/*.txt", "runs/wokwi/**/*.log",
    "runs/wokwi/final/**/*", "precheck.*/reports/*", "precheck.*/precheck.log",
    "gls.*/test/results.xml", "gls.*/netlist.sha256",
    "gls.*/*.log", "pdk/ihp-sg13cmos5l/SOURCES",
]
digests = {}
for pattern in patterns:
    for src in root.glob(pattern):
        if not src.resolve().is_relative_to(root) or not src.is_file():
            continue
        rel = src.relative_to(root)
        if str(rel) in digests:
            continue
        dest = out / rel
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dest)
        digest = hashlib.sha256()
        with dest.open("rb") as f:
            for chunk in iter(lambda: f.read(1024 * 1024), b""):
                digest.update(chunk)
        digests[str(rel)] = digest.hexdigest()
(out / "sha256.json").write_text(json.dumps(digests, indent=2, sort_keys=True))
print(out)
if (root / "DIAGNOSTIC_ONLY").exists() or not all(
    (out / "runs/wokwi/final" / view).is_file() and (out / "runs/wokwi/final" / view).stat().st_size
    for view in ("gds/tt_um_pairlane.gds", "lef/tt_um_pairlane.lef", "nl/tt_um_pairlane.nl.v")
):
    sys.exit("Partial or diagnostic evidence only. No complete final views.")
