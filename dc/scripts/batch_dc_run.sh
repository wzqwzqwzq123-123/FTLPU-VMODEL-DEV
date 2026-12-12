#!/bin/bash

set -eo pipefail
umask 077

# Standard-cell corner and matching SRAM corner, one pair per run.
corners=(
    "ssg0p9v125c ssg_cworstt_0p90v_0p90v_125c"
    # Enable another pair only after all seven SRAM DBs are available.
    # "ssg0p9v0c ssg_cworstt_0p90v_0p90v_0c"
)

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd -P)"
DC_BIN=/ts/tools/synopsys/dc/R-2020.09-SP5/bin/dc_shell

# Load the company EDA environment before running DC.
source /home/zqwang/bashrc
set -euo pipefail

# Run each selected corner in its own directory.
mkdir -p "$SCRIPT_DIR"/{dc_work,output,run_log}

for corner in "${corners[@]}"; do
    read -r OPERATING_CONDITION SRAM_CORNER <<< "$corner"
    export OPERATING_CONDITION SRAM_CORNER

    work=$(mktemp -d --suffix=_sram_cg_auto "$SCRIPT_DIR/dc_work/lpu28_${OPERATING_CONDITION}_$(date +%Y%m%dT%H%M%S)_XXXXXX")
    export LPU_RUN_NAME=${work##*/}
    out="$SCRIPT_DIR/output/$LPU_RUN_NAME"
    log="$out/dc_log/console.log"

    mkdir "$out"
    mkdir "$work/WORK" "$out"/{reports,syn_netlist,sdc,dc_log}
    touch "$log"
    ln "$log" "$SCRIPT_DIR/run_log/$LPU_RUN_NAME.log"
    ln -s "$log" "$work/current-console"
    live="$SCRIPT_DIR/run_log/sram_cg_auto.live"
    [[ ! -e "$live" || -L "$live" ]] || exit 1
    mv -Tf "$work/current-console" "$live"

    # Keep the console visible and capture the DC exit status.
    cd "$work"
    printf 'Run %s\nOutput %s\n' "$LPU_RUN_NAME" "$out"
    status=0
    "$DC_BIN" -no_init -f "$SCRIPT_DIR/batch_compile.tcl" 2>&1 | tee "$log" || status=$?
    if (( status == 0 )) && ! grep -Fxq 'LPU DC COMPLETE' "$log"; then
        status=1
    fi
    echo "$status" > "$out/dc_log/exit_status"
    if (( status != 0 )); then exit "$status"; fi
done
