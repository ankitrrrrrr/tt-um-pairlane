#!/usr/bin/env bash
# Disposable staging tree, never pass the repository root to a container.
# Requires the pinned TT Python environment on PATH, Git, Ciel and Docker.
set -euo pipefail
cd "$(dirname "$0")/.."
tools=18d837117bb87eb958fb0bd8702b498aed1652f7
pdk=ihp-sg13cmos5l
revision=e73adb4045731ddec21634146d536380057f6a26
image=ghcr.io/librelane/librelane:3.1.0
[[ ! -L runs ]] || exit 1
mkdir -p runs
out=$(mktemp -d "$PWD/runs/cmos5l.XXXXXXXX")
echo "Local candidate: $out"
[[ ! -L src && ! -L info.yaml && ! -L runs ]] || exit 1
mkdir "$out/src"
cp info.yaml "$out/"
for name in config.json tt_um_pairlane.sdc tt_um_pairlane.v host_spi.v lane.v imem.v pin_map.v dft_params.vh; do
  [[ ! -L src/$name ]] || exit 1
  cp "src/$name" "$out/src/"
done
git rev-parse HEAD > "$out/base-commit.txt"
cd "$out"
shasum -a 256 info.yaml src/* > inputs.sha256
git init -q tt
git -C tt fetch --depth=1 https://github.com/TinyTapeout/tt-support-tools.git "$tools"
git -C tt checkout -q --detach FETCH_HEAD
python3 tt/tt_tool.py --create-user-config --pdk "$pdk"
ciel enable --pdk-root "$PWD/pdk" --pdk "$pdk" "$revision"
docker pull "$image"
docker image inspect "$image" --format '{{.Architecture}} {{.RepoDigests}}' >image.txt
mkdir -p runs/wokwi
set +e
docker run --rm --network none -v "$PWD:/work" -w /work \
  -e PDK_ROOT=/work/pdk -e PDK="$pdk" "$image" librelane \
  --manual-pdk --pdk-root /work/pdk --pdk "$pdk" -j "${JOBS:-2}" \
  --run-tag wokwi --force-run-dir runs/wokwi --hide-progress-bar \
  src/config_merged.json 2>&1 | tee harden.log
status=("${PIPESTATUS[@]}")
set -e
echo "${status[0]}" > harden.exit
if [[ ${status[1]} != 0 ]]; then echo "Log write failed" >&2; exit 1; fi
exit "${status[0]}"
