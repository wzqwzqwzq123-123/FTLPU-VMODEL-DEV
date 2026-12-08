#!/usr/bin/env bash
# Compile the current source snapshot; keep all products isolated under OUT.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
OUT=${1:-"$ROOT/build/vcs_vxm_sequential_$(date +%Y%m%d_%H%M%S)"}
mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
export VCS_HOME=${VCS_HOME:-/home/EDA/synopsys/vcs/X-2025.06-SP1}
export PATH="$VCS_HOME/bin:$PATH"
export SNPSLMD_LICENSE_FILE=${LPU_VCS_LICENSE:-27080@eda.ic}
export LM_LICENSE_FILE=$SNPSLMD_LICENSE_FILE
cd "$ROOT"
vcs -full64 -sverilog -timescale=1ns/1ps \
  -f sim/filelist_program_load_system.f sim/tb/lpu_top_vxm_sequential_program_tb.sv \
  -top lpu_top_vxm_sequential_program_tb -Mdir="$OUT/csrc" -o "$OUT/simv" \
  -l "$OUT/compile.log" > "$OUT/console.log" 2>&1
cd "$OUT"
./simv -l "$OUT/run.log" >> "$OUT/console.log" 2>&1
grep -q 'VXM_SEQUENTIAL_PROGRAM_PASS' "$OUT/run.log"
./simv +NATIVE_VXM_EIGHT -l "$OUT/eight.log" >> "$OUT/console.log" 2>&1
grep -q 'VXM_EIGHT_FRONTENDS_PASS' "$OUT/eight.log"
./simv +NATIVE_VXM_CONFLICT -l "$OUT/conflict.log" >> "$OUT/console.log" 2>&1
grep -q 'VXM_STREAM_CONFLICT_PASS' "$OUT/conflict.log"
