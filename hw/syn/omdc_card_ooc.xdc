# Out-of-context constraints for omdc_card_core: the core clock and the two
# MAC receive clocks, all 322.265625 MHz but unrelated (each receive clock is
# recovered from its line). The ports are registered on both sides in the
# shell, so they get half a cycle each way, against their own clock.

create_clock -name clk   -period 3.103 [get_ports clk]
create_clock -name a_clk -period 3.103 [get_ports a_clk]
create_clock -name b_clk -period 3.103 [get_ports b_clk]
set_clock_uncertainty 0.100 [get_clocks {clk a_clk b_clk}]

set a_ins [get_ports {a_valid a_data[*] a_keep[*] a_last a_err}]
set b_ins [get_ports {b_valid b_data[*] b_keep[*] b_last b_err}]
set ins  [remove_from_collection [all_inputs] [get_ports {clk a_clk b_clk arst}]]
set ins  [remove_from_collection [remove_from_collection $ins $a_ins] $b_ins]
set outs [remove_from_collection [all_outputs] [get_ports {a_ovf b_ovf}]]
set_input_delay  -clock clk   1.550 $ins
set_output_delay -clock clk   1.550 $outs
set_input_delay  -clock a_clk 1.550 $a_ins
set_input_delay  -clock b_clk 1.550 $b_ins
set_output_delay -clock a_clk 1.550 [get_ports a_ovf]
set_output_delay -clock b_clk 1.550 [get_ports b_ovf]

# The only paths between the clocks are the receive crossings (rx_cdc): the
# Gray pointers into their two-flop synchronizers, and the distributed-RAM
# read (written on the receive clock, read in the core clock two synchronizer
# cycles after its pointer was written). Bound them to one period without
# clock skew instead of cutting them, so a pointer bit never arrives a cycle
# later than its neighbours and the data is settled before its pointer.
# (written out: XDC accepts only a subset of Tcl)
set_max_delay -datapath_only -from [get_clocks a_clk] -to [get_clocks clk]   3.103
set_max_delay -datapath_only -from [get_clocks clk]   -to [get_clocks a_clk] 3.103
set_max_delay -datapath_only -from [get_clocks b_clk] -to [get_clocks clk]   3.103
set_max_delay -datapath_only -from [get_clocks clk]   -to [get_clocks b_clk] 3.103
set_bus_skew -from [get_cells -hier -filter {NAME =~ *u_cdc_*/wgray_reg*}] \
             -to   [get_cells -hier -filter {NAME =~ *u_cdc_*/wg_s1_reg*}] 1.5
set_bus_skew -from [get_cells -hier -filter {NAME =~ *u_cdc_*/rgray_reg*}] \
             -to   [get_cells -hier -filter {NAME =~ *u_cdc_*/rg_s1_reg*}] 1.5

# arst is asynchronous: it only presets the rst_sync flops (their release is
# synchronous to each clock).
set_false_path -from [get_ports arst]
