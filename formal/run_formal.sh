#!/usr/bin/env bash
# Prove each labelled property in pio_props.vh (one state machine, proved on
# block 0's sm0 while the other three run alongside), block_props.vh (block 0)
# and top_props.vh (top level) with Yosys' built-in SAT solver
# (BMC base case + k-induction, no external SMT solver needed).
#
# Usage: formal/run_formal.sh [path/to/project.v] [max_steps] [property ...]
# FORMAL_TIMEOUT (seconds, default 600) bounds each property; one that runs out
# is reported UNKNOWN.
# Counterexample traces are written to formal/build/<property>.vcd
set -u

here=$(cd "$(dirname "$0")" && pwd)
src=$(realpath "${1:-$here/../src/project.v}")
steps=${2:-20}
build="$here/build"
mkdir -p "$build"

props=$(cat "$here/top_props.vh" "$here/block_props.vh" "$here/pio_props.vh" | grep -oE '^\s*p_[a-z0-9_]+:' | tr -d ' :\r')
if [ $# -gt 2 ]; then shift 2; props="$*"; fi
limit=${FORMAL_TIMEOUT:-600}
pass=0
fail=0
unknown=0

for p in $props; do
  log="$build/$p.log"
  rm -f "$build/$p.vcd"
  timeout "$limit" yosys -q -l "$log" -p "
    read_verilog -formal -DFORMAL -I $here $src
    prep -top tt_um_ryanalumkal
    flatten
    async2sync
    memory_map
    opt_clean
    chformal -assert -remove t:\$assert n:$p n:blk0.$p n:blk0.sm0.$p %u %u %d
    select -assert-max 1 t:\$assert
    sat -tempinduct -prove-asserts -set-init-zero -seq 1 -maxsteps $steps \
        -show-public -dump_vcd $build/$p.vcd
  " > /dev/null 2>&1
  rc=$?

  if [ "$rc" -eq 124 ]; then
    printf "UNKNOWN  %s (timed out after %s s; raise FORMAL_TIMEOUT)\n" "$p" "$limit"
    unknown=$((unknown + 1))
  elif grep -q "^ERROR: Assertion failed: selection" "$log"; then
    printf "ERROR    %s (more than one assertion selected: the name is ambiguous)\n" "$p"
    unknown=$((unknown + 1))
  elif ! grep -q "Import proof for assert" "$log"; then
    printf "ERROR    %s (no assertion left: an unknown name, or Yosys optimised it away as constant true; nothing proven)\n" "$p"
    unknown=$((unknown + 1))
  elif grep -q "^ERROR" "$log"; then
    printf "ERROR    %s (%s)\n" "$p" "$(grep -m1 '^ERROR' "$log")"
    unknown=$((unknown + 1))
  elif grep -q "Induction step proven: SUCCESS" "$log"; then
    printf "PASS     %s\n" "$p"
    pass=$((pass + 1))
  elif grep -q "model found for base case: FAIL" "$log"; then
    printf "FAIL     %s (counterexample: formal/build/%s.vcd)\n" "$p" "$p"
    fail=$((fail + 1))
  else
    printf "UNKNOWN  %s (base case holds for %s steps, induction did not close)\n" "$p" "$steps"
    unknown=$((unknown + 1))
  fi
done

echo "pass=$pass fail=$fail unknown=$unknown"
[ "$fail" -eq 0 ] && [ "$unknown" -eq 0 ]
