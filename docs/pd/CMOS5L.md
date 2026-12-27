# CMOS5L release procedure

Use the [official IHP template](https://github.com/TinyTapeout/ttihp-verilog-template)
and the [competition rules](https://www.tinytapeout.com/competitions/jane-street-tt-protocol-emulator/).
The GDS workflow selects ttihp27a and ihp-sg13cmos5l. It also runs the viewer,
which deploys to Pages. Authorize publication and configure Pages before pushing.
Do not run the obsolete SG13G2 standalone STA script for this submission.

## Isolated local candidate

Install Docker, Git, Cairo, shasum and Python 3.11. The Docker VM must share the
build directory. On Homebrew macOS export DYLD_FALLBACK_LIBRARY_PATH=/opt/homebrew/lib
if cairocffi cannot locate Cairo. From the project root, with an existing runs
directory or after creating it, prepare a fresh environment.

```sh
mkdir -p runs
tools=$(mktemp -d "$PWD/runs/tools.XXXXXXXX")
git init -q "$tools/tt"
git -C "$tools/tt" fetch --depth=1 https://github.com/TinyTapeout/tt-support-tools.git 18d837117bb87eb958fb0bd8702b498aed1652f7
git -C "$tools/tt" checkout -q --detach FETCH_HEAD
python3.11 -m venv "$tools/build"
python3.11 -m venv "$tools/check"
"$tools/build/bin/pip" install -r "$tools/tt/requirements.txt" librelane==3.1.0
"$tools/check/bin/pip" install -r "$tools/tt/precheck/requirements.txt"
PATH="$tools/build/bin:$PATH" scripts/run_pd.sh
```

Use the printed candidate directory name as RUNID, including the cmos5l. prefix.
The local script runs the TT port checker, creates the TT configuration and
invokes LibreLane directly with the official PDK revision. It records the base
commit and the actual input hashes separately because a local candidate may
include uncommitted edits. It does not publish a TT submission or assert that
the base commit reproduces the candidate.

```sh
scripts/run_sta.sh "$RUNID"
PATH="$tools/check/bin:$PATH" scripts/precheck_local.sh "$RUNID"
# Activate the test environment with Icarus 13 on PATH.
scripts/gls_local.sh "$RUNID"
python3 scripts/collect_pd.py "$RUNID"
```

The collector also accepts partial runs, returning nonzero for missing GDS.
Inspect the original run for detailed step state and any uncollected reports.
The separate hosted action generates the submission package and runs GLS.
Use Icarus 13 with the PDK models and final netlist. Functional GLS does not
replace corner STA.

## Review gates

1. Verify 8×4 DEF, 1724.16 × 710.64 µm outline, Metal4 limit, 16.666 ns clock,
   five Verilog compilation units and included dft_params.vh. Check tool and
   PDK versions against the hosted action before comparing results.
2. Inspect area, utilization, clock tree, transition/fanout, global congestion,
   detailed route violations, antenna, DRC, LVS and required TT checks.
3. Review all timing corners, WNS/TNS for setup and hold, reset recovery/removal
   and endpoints. Only async host data to the first three synchronizer flops is
   excepted. Reset release and scan controls must meet clk timing. Boundary
   delays of 2 ns max and 0.5 ns min are block assumptions, not board measurements.
4. Require precheck and retain GLS and per-suite results. Archive GDS_logs,
   tt_submission, precheck and gatelevel_test_results outside expiring CI storage
   with run URL, exact passing SHA, resolved tool versions and SHA-256 hashes.
5. Preserve the passing candidate. Freeze production RTL. Any RTL, header,
   constraints, template, PDK or flow change requires a new full build and checks.
   Target optional features through lane programs. If Actions times out at six
   hours, diagnose the last step and use TT local hardening and its custom GDS
   action with validated artifacts. Never relabel local experiments as CI passes.

## Local review and evidence

Run the following with an Icarus 13 installation and cocotb on PATH.

```sh
CHECK_BIN="$tools/check/bin" scripts/review_pd.sh "$RUNID"
```

Review compares the current inputs against the candidate, checks the recorded
hardening exit status and physical metrics, checks extracted timing and SPI
exceptions, runs gate simulation and precheck, and takes an evidence snapshot.
The separate logs in review.*/ and the return codes in status.tsv show what
failed even if GDS was exported. The scripts reject an empty LEF. When Magic
runs out of memory it can leave an empty file that later surfaces as a
StopIteration in the antenna property checker. Check Docker OOM events and
the Magic log before diagnosing an antenna problem. Give the VM enough
headroom for stream-out, LEF generation and KLayout checks. A local check
uses host Python and the LibreLane image for KLayout and Magic. Hosted
precheck uses its own Nix environment.

The working configuration uses AREA 0 mapping, a placement target of 55%,
and timing repair after global routing. These knobs address routing density
and timing margin. They do not alter program storage, scan or clock frequency.
