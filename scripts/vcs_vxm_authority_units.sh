#!/usr/bin/env bash
# Verify the native Slice, arithmetic chains, production LUT ports and DEV issue adapter.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
out=${1:-"$root/build/vxm_authority_units_$(date +%Y%m%d_%H%M%S)"}
mkdir -p "$out"
out=$(cd "$out" && pwd)
export VCS_HOME=${VCS_HOME:-/home/EDA/synopsys/vcs/X-2025.06-SP1}
export PATH="$VCS_HOME/bin:$PATH"
export SNPSLMD_LICENSE_FILE=${LPU_VCS_LICENSE:-${SNPSLMD_LICENSE_FILE:-27080@eda.ic}}
export LM_LICENSE_FILE=${LM_LICENSE_FILE:-$SNPSLMD_LICENSE_FILE}
cd "$root"

run_unit() {
    local source=$1 marker=$2
    local top=${source##*/} dir="$out/${source##*/}"
    local -a extras=()
    mkdir -p "$dir"
    if [[ "$top" == lpu_vxm_log_tb ]]; then
        extras+=(sim/tb/vxm/lpu_vxm_log_reference_pkg.sv)
        mkdir -p "$dir/sim/vectors"
        cp sim/vectors/vxm_log_{lut,cases}.hex "$dir/sim/vectors/"
    fi
    if [[ "$top" == lpu_vxm_slice_tb ]]; then
        extras+=(-debug_access+all)
        mkdir -p "$dir/build/vcs/vxm_slice"
    fi
    # Filelist entries are relative to the project root. Give VCS private working
    # space with the same source paths so incidental compiler output stays here.
    local compile_dir
    compile_dir=$(mktemp -d "$dir/compile.XXXXXX") || return 1
    ln -s "$root/rtl" "$root/sim" "$compile_dir/" || return 1
    (cd "$compile_dir" &&
        vcs -full64 -sverilog -timescale=1ns/1ps -f sim/filelist_program_load_system.f \
            "${extras[@]}" "sim/tb/vxm/$source.sv" -top "$top" -Mdir="$dir/csrc" \
            -o "$dir/simv" -l "$dir/compile.log") >"$dir/compile.console" 2>&1 || return 1
    (cd "$dir" && "$dir/simv" -l run.log) >"$dir/run.console" 2>&1 || return 1
    grep -Fq "$marker" "$dir/run.log" || return 1
    if [[ "$top" == lpu_vxm_slice_bf16_special_tb || "$top" == lpu_vxm_slice_fp32_special_tb ]]; then
        (cd "$dir" && "$dir/simv" +LUT_COLLISION -l collision.log) >"$dir/collision.console" 2>&1 || return 1
        grep -Fq VXM_LUT_COLLISION_NEGATIVE_PASS "$dir/collision.log" || return 1
    fi
}

failed=0
while read -r source marker; do
    if run_unit "$source" "$marker"; then
        printf 'PASS %s\n' "$source"
    else
        printf 'FAIL %s (see %s/%s)\n' "$source" "$out" "${source##*/}" >&2
        failed=1
    fi
done <<'UNITS'
lpu_vxm_slice_issue_adapter_tb VXM_SLICE_ISSUE_ADAPTER_PASS
lpu_vxm_slice_tb LPU_VXM_SLICE_TB_PASS
lpu_vxm_slice_bf16_special_tb LPU_VXM_SLICE_BF16_SPECIAL_TB_PASS
lpu_vxm_slice_fp32_special_tb LPU_VXM_SLICE_FP32_SPECIAL_TB_PASS
chains/lpu_vxm_lane_chain_tb LPU_VXM_LANE_CHAIN_TB_PASS
chains/lpu_vxm_superlane_lockstep_tb LPU_VXM_SUPERLANE_LOCKSTEP_TB_PASS
lpu_vxm_tile_special_paths_tb LPU_VXM_TILE_SPECIAL_PATHS_TB_PASS
lpu_vxm_tile_lut_tb LPU_VXM_TILE_LUT_TB_PASS
lpu_vxm_log_tb VXM_LOG TEST_PASS
UNITS
exit "$failed"
