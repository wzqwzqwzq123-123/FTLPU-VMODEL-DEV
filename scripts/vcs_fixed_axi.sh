#!/usr/bin/env bash
# Run from the repository containing rtl_sram_cg. VCS and the foundry models
# referenced by the DC product filelist must be available on the EDA host.
set -euo pipefail
repo=$(cd "$(dirname "$0")/.." && pwd)
out=${1:?Specify an isolated VCS output directory}
mkdir -p "$out"
out=$(cd "$out" && pwd)
cd "$repo/rtl_sram_cg"
for tiles in 2 4; do
  vcs -full64 -sverilog -timescale=1ns/1ps -top lpu_top -pvalue+lpu_top.T=$tiles \
    -f filelist_cg.f -Mdir="$out/top_csrc$tiles" -o "$out/top$tiles" -l "$out/top$tiles.log"
  vcs -full64 -sverilog -timescale=1ns/1ps +notimingcheck -top fixed_axi_system_tb \
    -pvalue+fixed_axi_system_tb.T=$tiles -f filelist_cg.f ../sim/tb/fixed_axi_system_tb.sv \
    -Mdir="$out/tb_csrc$tiles" -o "$out/test$tiles" -l "$out/tb_compile$tiles.log"
  for scenario in {0..11}; do
    log="$out/test${tiles}_case${scenario}.log"
    (cd "$out"; "./test$tiles" "+CASE=$scenario" -l "$log")
    grep -q "^FIXED_AXI_SYSTEM_PASS T=$tiles CASE=$scenario " "$log"
  done
done
vcs -full64 -sverilog -timescale=1ns/1ps -top fixed_inst_axi_tb \
  program_load/lpu_program_axi_read.sv ../sim/tb/fixed_inst_axi_tb.sv \
  -Mdir="$out/inst_csrc" -o "$out/inst" -l "$out/inst_compile.log"
(cd "$out"; ./inst -l "$out/inst.log")
grep -q '^FIXED_INST_AXI_PASS ' "$out/inst.log"
