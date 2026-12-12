# Clock definition

set CLK_PERIOD 2.0
set CLK_HALF_PERIOD [expr {$CLK_PERIOD / 2.0}]

set main_clk_port [get_ports -exact clk_i]
set reset_port    [get_ports -exact rst_ni]

create_clock -name clk_i -period $CLK_PERIOD -waveform [list 0.0 $CLK_HALF_PERIOD] $main_clk_port
set main_clock [get_clocks clk_i]

# Clock uncertainty and slew

set lib_max_transition 0.377
set ref_uncertainty    [expr {0.05 * $CLK_PERIOD}]
set ref_slew           [expr {min(0.05 * $CLK_PERIOD, $lib_max_transition)}]

set_clock_uncertainty $ref_uncertainty $main_clock
set_clock_transition  $ref_slew $main_clock

# Transition and fanout constraints

set_max_transition $lib_max_transition [current_design]
set_max_fanout 32 [current_design]

# Optional input and output delays, in ns, relative to clk_i.
# Provide port patterns, min and max together. Exclude the clock and asynchronous reset.

set timed_inputs [remove_from_collection [all_inputs] [add_to_collection $main_clk_port $reset_port]]
set timed_outputs [all_outputs]
foreach direction {INPUT OUTPUT} {
    set port_key ${direction}_DELAY_PORTS
    set min_key ${direction}_DELAY_MIN_NS
    set max_key ${direction}_DELAY_MAX_NS
    set provided [expr {[info exists ::env($port_key)] + [info exists ::env($min_key)] +
                        [info exists ::env($max_key)]}]
    if {$provided == 0} continue
    if {$provided != 3 || [llength $::env($port_key)] == 0} {error "Incomplete $direction delay budget"}
    if {$::env($min_key) > $::env($max_key)} {error "Minimum $direction delay exceeds maximum"}
    if {$direction eq "INPUT"} {
        set eligible $timed_inputs
        set delay_cmd set_input_delay
    } else {
        set eligible $timed_outputs
        set delay_cmd set_output_delay
    }
    set assigned ""
    foreach pattern $::env($port_key) {
        set selected [get_ports -quiet $pattern]
        if {![sizeof_collection $selected] || [sizeof_collection [remove_from_collection $selected $eligible]]} {
            error "Unknown, clock/reset or wrong-direction $direction budget pattern: $pattern"
        }
        set assigned [add_to_collection -unique $assigned $selected]
    }
    $delay_cmd -clock $main_clock -min $::env($min_key) $assigned
    $delay_cmd -clock $main_clock -max $::env($max_key) $assigned
    if {$direction eq "INPUT"} {
        set timed_inputs [remove_from_collection $timed_inputs $assigned]
    } else {
        set timed_outputs [remove_from_collection $timed_outputs $assigned]
    }
}

puts "Clock period = $CLK_PERIOD ns, slew = $ref_slew ns, uncertainty = $ref_uncertainty ns"
