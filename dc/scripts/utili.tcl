# Read one filelist entry per line.
proc file_lines {path} {
    set fp [open $path r]
    set data [read $fp]
    close $fp
    return [split [string trimright $data "\r\n"] "\n"]
}

# Keep RTL order and omit the simulation-only models from the SRAM_CG list.
proc design_sources {} {
    global RTL_DIR FILELIST SRAM_ROOT MACROS STD_SIM_MODEL
    set sim_only [list "+define+ARM_UD_MODEL" "+incdir+$SRAM_ROOT/macros/lpu_sp_8192x64" \
        "../vcs/scripts/lpu_mem_data_model.v" "-v $STD_SIM_MODEL"]
    foreach macro $MACROS {
        lappend sim_only [file join $SRAM_ROOT macros $macro $macro.v]
    }
    set paths {}
    foreach raw [file_lines $FILELIST] {
        set line [string trim $raw]
        if {$line eq "" || [regexp {^(#|//)} $line]} continue
        if {[lsearch -exact $sim_only $line] >= 0} continue
        if {[file extension $line] ne ".sv" || [file pathtype $line] ne "relative" || ".." in [file split $line]} {
            error "Unexpected RTL entry in $FILELIST: $line"
        }
        lappend paths [file join $RTL_DIR $line]
    }
    return $paths
}

# Select one timing DB per macro from the SRAM delivery manifest.
proc macro_dbs {root corner macros} {
    set rows [file_lines [file join $root manifest deliverables.tsv]]
    set selected [dict create]

    foreach row [lrange $rows 1 end] {
        lassign [split [string trimright $row "\r"] "\t"] macro pvt kind relative bytes
        if {$kind eq "DB" && $pvt eq $corner && $macro in $macros} {
            dict set selected $macro [file join $root $relative]
        }
    }

    set result {}
    foreach macro $macros {
        if {![dict exists $selected $macro]} {error "Missing SRAM DB for $macro at $corner"}
        lappend result [dict get $selected $macro]
    }
    return $result
}

# DC 2020.09 rejects default function arguments. Materialize only the affected
# compilation units in this run; leave the published sources and filelists intact.
proc dc_compatible_sources {sources work_dir} {
    set edits [dict create \
        lpu_miu_cfg_pkg.sv [list {int max_beats = MIU_MAX_BURST_BEATS} {int max_beats}] \
        lpu_idma_engine.sv [list {burst_beats(addr, to_issue)} {burst_beats(addr, to_issue, MIU_MAX_BURST_BEATS)}]]
    dict set edits lpu_mem_macro_scheduler.sv [list \
        {assign prime_mode_w = (prime_i === 1'b1) && !run_i;} \
        {always_comb begin
            prime_mode_w = 1'b0;
            if (prime_i) prime_mode_w = !run_i;
        end}]
    dict set edits lpu_hemisphere.sv [list {begin : g_native_status} {if (1) begin : g_native_status}]
    dict set edits lpu_vxm_lut_sram.sv [list \
            {if ((write_address_i < ENTRY_COUNT) !== 1'b1)
          fault_o <= 1'b1;} \
            {case (write_address_i < ENTRY_COUNT)
          1'b1: ;
          default: fault_o <= 1'b1;
        endcase}]
    # Internal optional ports are explicitly driven in lpu_top's hierarchy.
    # Top-level optional inputs must be driven or tied low by the integration.
    set tri0_units {lpu_top.sv lpu_program_control_system.sv lpu_dma_data_channel.sv lpu_vxm_subsystem.sv lpu_vxm_slice.sv}
    set result {}
    foreach path $sources {
        set name [file tail $path]
        set has_pull_port [expr {[lsearch -exact $tri0_units $name] >= 0}]
        if {[dict exists $edits $name] || $has_pull_port} {
            set fp [open $path r]
            set content [read $fp]
            close $fp
            if {$has_pull_port} {
                regsub -all {\minput([[:blank:]]+)tri0\M} $content {input\1wire} content
            }
            set replacements {}
            if {[dict exists $edits $name]} {set replacements [dict get $edits $name]}
            foreach {old new} $replacements {
                # Native RTL may already implement a synthesizable equivalent.
                if {[string first $old $content] < 0} continue
                if {$name eq "lpu_hemisphere.sv" && [string first $new $content] >= 0} continue
                if {[string first $old $content] != [string last $old $content]} {
                    error "Source changed; recheck DC compatibility edit in $path: $old"
                }
                set content [string map [list $old $new] $content]
            }
            set dir [file join $work_dir dc_compat [file tail [file dirname $path]]]
            file mkdir $dir
            set path [file join $dir $name]
            set fp [open $path w]
            puts -nonewline $fp $content
            close $fp
        }
        lappend result $path
    }
    return $result
}

# DC reporting and SRAM clock connectivity
proc intersect_objects {a b} {
    return [remove_from_collection $a [remove_from_collection $a $b]]
}
proc leaf_pins_on {pins_or_ports} {
    set nets [get_nets -quiet -of_objects $pins_or_ports]
    if {![sizeof_collection $nets]} {return ""}
    return [get_pins -quiet -leaf -of_objects $nets]
}
proc macro_cells {} {
    global MACROS
    set terms {}
    foreach ref $MACROS {lappend terms "ref_name == $ref"}
    return [get_cells -hierarchical -quiet -filter [join $terms " || "] *]
}
proc check_sram_clocks {gates macros} {
    # Master clock must directly reach every explicit CP. Each macro reads the same
    # bank gate after optimization. Capture the actual bank-to-macro wiring by full name.
    set raw [leaf_pins_on [get_ports clk_i]]
    set clock_pins [get_pins -of_objects $macros -filter {name == clk}]
    if {[sizeof_collection $clock_pins] != [sizeof_collection $macros]} {error "Missing SRAM clk pin"}
    set cp [get_pins -of_objects $gates -filter {name == CP}]
    if {[sizeof_collection $cp] != [sizeof_collection $gates] ||
        [sizeof_collection [remove_from_collection $cp $raw]]} {error "Explicit ICG input disconnected or gated twice"}
    set connection [dict create]
    foreach_in_collection g $gates {
        set q [get_pins -of_objects $g -filter {name == Q}]
        set loads [leaf_pins_on $q]
        # Filter local pin names first so this loop scales with one bank's fanout.
        if {![sizeof_collection $loads]} continue
        set ram_pins [filter_collection $loads {name == clk}]
        foreach_in_collection p $ram_pins {
            set cell [get_cells -of_objects $p]
            if {[lsearch -exact $::MACROS [get_attribute $cell ref_name]] >= 0} {
                dict set connection [get_object_name $cell] [get_object_name $g]
            }
        }
    }
    if {[dict size $connection] != [sizeof_collection $macros]} {error "A hard SRAM clock lost its explicit bank ICG"}
    return $connection
}
proc compare_bank_clocks {before after} {
    if {[dict size $before] != [dict size $after]} {error "SRAM instance count changed in clock-gated banks"}
    dict for {ram gate} $before {
        if {![dict exists $after $ram] || [dict get $after $ram] ne $gate} {
            error "SRAM clock driver changed: $ram (expected $gate)"
        }
    }
}
proc timing_coverage {} {
    global timed_inputs timed_outputs
    puts "Inputs with no external delay budget ([sizeof_collection $timed_inputs]):"
    foreach_in_collection p $timed_inputs {puts [get_object_name $p]}
    puts "Outputs with no external delay budget ([sizeof_collection $timed_outputs]):"
    foreach_in_collection p $timed_outputs {puts [get_object_name $p]}
    puts "rst_ni: asynchronous active low, external release timing unspecified."
    check_timing -include {no_input_delay unconstrained_endpoints}
}
