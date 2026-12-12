set SCRIPTS_DIR [file dirname [file normalize [info script]]]
source [file join $SCRIPTS_DIR env_set.tcl]
source [file join $SCRIPTS_DIR utili.tcl]

if {[file normalize [pwd]] ne [file normalize $work]} {error "Use the shell launcher for this work directory"}

#-----------------
# Library Define
#-----------------
set SRAM_DB_LIST [macro_dbs $SRAM_ROOT $SRAM_CORNER $MACROS]
set start_errors [get_message_info -error_count]
set_host_options -max_cores $DC_MAX_CORES
report_host_options
puts "Run=$run RTL=$RTL_DIR list=$FILELIST top=$TopName corner=$OPERATING_CONDITION mode=sram_cg_auto"
puts "Target=$STD_CELL_DB SRAM=$SRAM_DB_LIST"
set_svf [file join $logs default.svf]
define_design_lib WORK -path [file join $work WORK]
set_app_var target_library [list $STD_CELL_DB]
set_app_var link_library [concat [list * $STD_CELL_DB] $SRAM_DB_LIST]
foreach db [concat [list $STD_CELL_DB] $SRAM_DB_LIST] {read_file -format db $db}
if {[sizeof_collection [get_lib_cells -quiet $STD_LIB_NAME/$ICG_REF]] != 1} {
    error "Missing 12-track RVT ICG: $STD_LIB_NAME/$ICG_REF"
}
foreach ref $MACROS {
    if {[sizeof_collection [get_lib_cells -quiet */$ref]] != 1} {error "Missing or ambiguous SRAM library cell: $ref"}
}

#-----------------
# Read Source Files
#-----------------
set SOURCE_FILES [dc_compatible_sources [design_sources] $work]
analyze -format sverilog -library WORK -define SYNTHESIS $SOURCE_FILES
elaborate $TopName -library WORK
if {[sizeof_collection [get_designs -quiet $TopName]] != 1} {error "Elaboration failed: $TopName"}
current_design $TopName
link
uniquify
link
if {[get_message_info -error_count] > $start_errors} {error "Errors while loading inputs or linking"}

#-----------------
# Operating Conditions and Wire Load Model
#-----------------
set_operating_conditions -library $STD_LIB_NAME $OPERATING_CONDITION
set_wire_load_mode $WLM_MODE
set_wire_load_selection_group -library $STD_LIB_NAME $WLM_GROUP [current_design]
set_wire_load_model -name $WLM -library $STD_LIB_NAME [current_design]

#-----------------
# Pre-compile Check
#-----------------
source $INPUT_SDC
puts "Clock slew=$ref_slew ns, uncertainty=$ref_uncertainty ns; ZeroWireload has zero wire length."
redirect -file [file join $reports pre_design.rpt] {check_design}
redirect -file [file join $reports pre_timing_coverage.rpt] {timing_coverage}

#-----------------
# Clock Gating
#-----------------
set srams [macro_cells]
if {![sizeof_collection $srams]} {error "No hard SRAM instances linked"}
set explicit [get_cells -hierarchical -quiet -filter "ref_name == $ICG_REF" *]
if {![sizeof_collection $explicit]} {error "Expected explicit SRAM/LUT clock gates in rtl_sram_cg"}
set explicit_names [get_object_name $explicit]
set before [check_sram_clocks $explicit $srams]

# Prevent automatic gating on registers already driven by an explicit gate.
identify_clock_gating -gating_elements $explicit
set_dont_touch $explicit true
set q [get_pins -of_objects $explicit -filter {name == Q}]
set registered_pins [intersect_objects [all_registers -clock_pins] [leaf_pins_on $q]]
if {[sizeof_collection $registered_pins]} {
    set gated_regs [remove_from_collection [get_cells -of_objects $registered_pins] $srams]
    if {[sizeof_collection $gated_regs]} {set_clock_gating_objects -exclude $gated_regs}
}

set_clock_gating_style \
    -positive_edge_logic integrated \
    -control_point before \
    -minimum_bitwidth 4 \
    -max_fanout 32

set_fix_multiple_port_nets -all -buffer_constants [get_designs *]
if {[get_message_info -error_count] > $start_errors} {error "Constraint or gating setup failed"}

#-----------------
# Compile
#-----------------
compile_ultra -gate_clock -no_autoungroup
compile_ultra -incremental -gate_clock -no_autoungroup

#-----------------
# Post-compile Check
#-----------------
set srams [macro_cells]
if {![sizeof_collection $srams]} {error "No hard SRAM remains after compile"}
set all_gates [get_cells -hierarchical -quiet -filter $ICG_FILTER *]
set preserved [get_cells -exact $explicit_names]
if {[sizeof_collection $preserved] != [llength $explicit_names] ||
    [sizeof_collection [filter_collection $preserved "ref_name != $ICG_REF"]]} {
    error "An explicit SRAM ICG was lost or replaced"
}
set after [check_sram_clocks $preserved $srams]
compare_bank_clocks $before $after
set inferred [remove_from_collection $all_gates $preserved]
if {[sizeof_collection $preserved] && [sizeof_collection $inferred]} {
    set explicit_loads [leaf_pins_on [get_pins -of_objects $preserved -filter {name == Q}]]
    set auto_cp [get_pins -of_objects $inferred -filter {name == CP}]
    if {[sizeof_collection [intersect_objects $auto_cp $explicit_loads]]} {
        error "An inferred ICG is cascaded on an explicitly gated SRAM/LUT clock"
    }
}

#-----------------
# Save Report Files
#-----------------
redirect -file [file join $reports clock_gate_origin.rpt] {
    puts "Pre-rename hierarchy, explicit SRAM/LUT gates: [sizeof_collection $preserved]; inferred gates: [sizeof_collection $inferred]"
    foreach_in_collection g $preserved {puts "explicit [get_object_name $g] [get_attribute $g ref_name]"}
    foreach_in_collection g $inferred {puts "inferred [get_object_name $g] [get_attribute $g ref_name]"}
    foreach ref $MACROS {puts "$ref [sizeof_collection [filter_collection $srams "ref_name == $ref"]]"}
}
redirect -file [file join $logs change_names.log] {change_names -rules verilog -hierarchy -verbose}
redirect -file [file join $reports post_design.rpt] {check_design}
redirect -file [file join $reports post_timing_coverage.rpt] {timing_coverage}
foreach {name command} {
    area {report_area} area_hierarchy {report_area -hierarchy}
    timing_max {report_timing -delay_type max -max_paths 20}
    timing_min {report_timing -delay_type min -max_paths 20}
    violations {report_constraint -all_violators} fanout {report_constraint -max_fanout}
    qor {report_qor} design {report_design} clock_gating {report_clock_gating}
    clock_gating_elements {report_clock_gating -gating_elements}
    clocks {report_clock} wire_load {report_wire_load}
    power_vectorless {puts "Vectorless Estimate (no activity file)"; report_power}
    power_hierarchy_vectorless {puts "Vectorless Estimate (no activity file)"; report_power -hierarchy}
} {redirect -file [file join $reports $name.rpt] $command}

#-----------------
# Save Output Files
#-----------------
set design_base [file join $netlist $TopName]

write_file -format ddc -hierarchy -output $design_base.ddc
write_file -format verilog -hierarchy -output $design_base.v

write_sdc [file join $out sdc $TopName.sdc]
write_sdf -version 2.1 $design_base.sdf
set_svf -off

foreach f [list $design_base.ddc $design_base.v $design_base.sdf [file join $out sdc $TopName.sdc]] {
    if {![file isfile $f] || [file size $f] == 0} {error "Missing or empty synthesis output: $f"}
}
if {[get_message_info -error_count] > $start_errors} {error "DC issued errors; inspect the private run log"}

puts "LPU DC COMPLETE"
exit 0
