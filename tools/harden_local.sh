#!/usr/bin/env bash
# Harden the project locally with the same flow the GDS workflow runs
# (TinyTapeout/tt-gds-action@ttihp26b: tt-support-tools + LibreLane 3.0.5 in
# Docker, IHP SG13G2), instead of spending GitHub Actions minutes on it.
#
#   tools/harden_local.sh          harden the working tree (uncommitted changes included)
#   tools/harden_local.sh --gl     ... then run the gate-level tests on the result
#
# Needs Docker and Python 3. Takes ~1.5-2 h for the 8x4 design. Everything goes
# in $HARDEN_DIR (default ~/.cache/pioemu-harden): a Python venv, the PDK
# (fetched by ciel on the first run), the run (run/runs/wokwi) and, for --gl,
# Tiny Tapeout's Icarus Verilog 13 (Icarus 12 can't simulate the IHP cells).
# The GDS workflow is manual now (Actions tab, "gds", Run workflow): run it once
# before submitting, since the submission is built from that run's artifacts.
set -euo pipefail

repo=$(cd "$(dirname "$0")/.." && pwd)
work=${HARDEN_DIR:-$HOME/.cache/pioemu-harden}
gl=0; [ "${1:-}" = "--gl" ] && gl=1
mkdir -p "$work"
export PDK_ROOT="$work/pdk"

# Tools: tt-support-tools and LibreLane in a venv (versions as in the workflow)
if [ ! -x "$work/venv/bin/python" ]; then
  python3 -m venv "$work/venv"
  git clone -q --depth 1 https://github.com/TinyTapeout/tt-support-tools "$work/tt"
  "$work/venv/bin/pip" install -q -r "$work/tt/requirements.txt" librelane==3.0.5
  # yowasp-yosys (WebAssembly) can't see every path; tt_tool only uses it to
  # read the ports, which the system Yosys does as well, if there is one
  if command -v yosys > /dev/null; then
    printf '#!/bin/sh\nexec %s "$@"\n' "$(command -v yosys)" > "$work/venv/bin/yowasp-yosys"
    chmod +x "$work/venv/bin/yowasp-yosys"
  fi
fi
. "$work/venv/bin/activate"

# A fresh copy of the project, as a git repo with the real remote (tt_tool
# reads it), so the run never touches the working tree
run="$work/run"
mkdir -p "$run"
find "$run" -mindepth 1 -maxdepth 1 ! -name runs -exec rm -rf {} +
(cd "$repo" && git ls-files -co --exclude-standard -z src info.yaml docs LICENSE macro test host |
  xargs -0 cp --parents -t "$run")
cp -r "$work/tt" "$run/tt"
(cd "$run" && git init -q . && git remote add origin "$(git -C "$repo" remote get-url origin)" &&
  git add -A > /dev/null && git -c user.name=local -c user.email=local@localhost commit -qm local)

cd "$run"
echo "Hardening in $run (log: $work/harden.log) ..."
./tt/tt_tool.py --create-user-config --pdk ihp-sg13g2 > "$work/harden.log" 2>&1
./tt/tt_tool.py --harden --pdk ihp-sg13g2 >> "$work/harden.log" 2>&1
./tt/tt_tool.py --print-stats --pdk ihp-sg13g2 2>/dev/null || true

w=runs/wokwi
cat $w/*-misc-reportmanufacturability/manufacturability.rpt
grep -E "nom_" $w/*-openroad-stapostpnr/summary.rpt | awk -F'│' \
  '{printf "%-22s setup WS %s  hold WS %s  max cap vio %s  max slew vio %s\n", $2, $8, $3, $13, $14}'
python3 - <<'PY'
import json
m = json.load(open("runs/wokwi/final/metrics.json"))
for k in ("design__instance__area__stdcell", "design__instance__area__macros",
          "design__instance__utilization", "route__drc_errors", "design__lvs_error__count"):
    print("%-34s %s" % (k, m.get(k)))
PY

if [ $gl = 1 ]; then
  iv="$work/iverilog13"
  if [ ! -x "$iv/usr/bin/vvp" ]; then
    mkdir -p "$iv"
    curl -sSL -o "$iv/iv.deb" https://github.com/TinyTapeout/iverilog/releases/download/v13.0/iverilog_13.0-1_amd64.deb
    dpkg -x "$iv/iv.deb" "$iv"
    mkdir -p "$iv/bin"
    printf '#!/bin/sh\nexec %s/usr/bin/iverilog -B %s/usr/lib/ivl "$@"\n' "$iv" "$iv" > "$iv/bin/iverilog"
    printf '#!/bin/sh\nexec %s/usr/bin/vvp -M %s/usr/lib/ivl "$@"\n' "$iv" "$iv" > "$iv/bin/vvp"
    chmod +x "$iv/bin/"*
  fi
  pdk=$(ls -d "$PDK_ROOT"/ciel/ihp-sg13g2/versions/*/ | head -1)
  cp $w/final/nl/tt_um_ryanalumkal.nl.v test/gate_level_netlist.v   # the netlist the submission uses
  cd test
  pip install -q -r requirements.txt
  PATH="$iv/bin:$PATH" make -B GATES=yes PDK_ROOT="$pdk" > "$work/gl.log" 2>&1 || true
  grep -E "TESTS=| FAIL " "$work/gl.log"
fi
