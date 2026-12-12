set PROJECT_DIR [file dirname [file normalize [info script]]]
set LPU_ROOT    /home/zqwang/LPU
set SRAM_ROOT   /home/zqwang/sram

# RTL source and top-level design
set RTL_DIR   [file join $LPU_ROOT rtl_sram_cg]
set FILELIST  [file join $RTL_DIR filelist_cg.f]
set TopName   lpu_top
set INPUT_SDC [file join $PROJECT_DIR timing.sdc]

# Standard-cell and SRAM libraries for the selected corner
set OPERATING_CONDITION $::env(OPERATING_CONDITION)
set SRAM_CORNER         $::env(SRAM_CORNER)
set STD_FAMILY          tcbn28hpcplusbwp12t40p140
set STD_ROOT            /ts/lib/T28/logic/12track_extracted/rvt
set STD_LIB_NAME        ${STD_FAMILY}${OPERATING_CONDITION}
set STD_DIR [file join $STD_ROOT ${STD_FAMILY}_180a_nldm TSMCHOME digital Front_End timing_power_noise NLDM ${STD_FAMILY}_180a]
set STD_CELL_DB   [file join $STD_DIR $STD_LIB_NAME.db]
set STD_SIM_MODEL [file join $STD_ROOT ${STD_FAMILY}_170a_vlg TSMCHOME digital Front_End verilog ${STD_FAMILY}_170a $STD_FAMILY.v]

set MACROS {lpu_sp_8192x64 lpu_sp_3136x96 lpu_sp_1568x96 lpu_sp_8192x128 lpu_sp_4096x128 lpu_sp_1536x96 lpu_sp_512x128}

# Wire load and integrated clock gates
set WLM       ZeroWireload
set WLM_GROUP WireAreaForZero
set WLM_MODE  segmented
set ICG_REF   CKLNQD1BWP12T40P140
set ICG_FILTER {ref_name =~ CKLNQD*BWP12T40P140 || ref_name =~ CKLHQD*BWP12T40P140 || ref_name =~ CKLNQOPTMAD*BWP12T40P140}

# Work and output directories for this run
set run     $::env(LPU_RUN_NAME)
set work    [file join $PROJECT_DIR dc_work $run]
set out     [file join $PROJECT_DIR output $run]
set logs    [file join $out dc_log]
set netlist [file join $out syn_netlist]
set reports [file join $out reports]

# Use up to four CPU cores on the shared server.
set DC_MAX_CORES 4
if {[info exists ::env(DC_MAX_CORES)]} {
    set DC_MAX_CORES $::env(DC_MAX_CORES)
}
if {![string is integer -strict $DC_MAX_CORES] || $DC_MAX_CORES < 1 || $DC_MAX_CORES > 4} {
    error "DC_MAX_CORES must be in the range 1 to 4"
}
