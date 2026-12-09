# Constraints of the U55C shell (hw/shell/u55c/create_shell.tcl) beyond what
# the IP and board files provide. DRAFT, never run: check with report_clocks /
# report_cdc after the first implementation.
#
# The receive crossings (rx_cdc in omdc_card_core): the same rules as the
# out-of-context hw/syn/omdc_card_ooc.xdc, with the clocks taken from the
# crossing registers (the IP generates the clocks; their names are not fixed).
set clk_core [get_clocks -of_objects [get_pins -hierarchical -filter {NAME =~ *u_core/u_cdc_a/rbin_reg[0]/C}]]
set clk_a    [get_clocks -of_objects [get_pins -hierarchical -filter {NAME =~ *u_core/u_cdc_a/wbin_reg[0]/C}]]
set clk_b    [get_clocks -of_objects [get_pins -hierarchical -filter {NAME =~ *u_core/u_cdc_b/wbin_reg[0]/C}]]
set period   [get_property PERIOD $clk_core]
foreach {from to} [list $clk_a $clk_core $clk_core $clk_a $clk_b $clk_core $clk_core $clk_b] {
  set_max_delay -datapath_only -from $from -to $to $period
}
set_bus_skew -from [get_cells -hier -filter {NAME =~ *u_cdc_*/wgray_reg*}] \
             -to   [get_cells -hier -filter {NAME =~ *u_cdc_*/wg_s1_reg*}] 1.5
set_bus_skew -from [get_cells -hier -filter {NAME =~ *u_cdc_*/rgray_reg*}] \
             -to   [get_cells -hier -filter {NAME =~ *u_cdc_*/rg_s1_reg*}] 1.5
# arst feeds the reset synchronizers (rst_sync) only.
set_false_path -to [get_pins -hierarchical -filter {NAME =~ *u_core/u_rst*/s_reg*/PRE}]
# ... and the receive MACs' reset synchronizers (xgmii_rx_bd, PCS/PMA-only shell).
set rs_pre [get_pins -quiet -hierarchical -filter {NAME =~ *mac_*/rs_reg*/PRE}]
if {[llength $rs_pre]} { set_false_path -to $rs_pre }
