# Constraints of the U55C shell (hw/shell/u55c/create_shell.tcl) beyond what
# the IP and board files provide. DRAFT, never run: check with report_clocks /
# report_cdc after the first implementation. An unmanaged Tcl constraint file
# (if / foreach, which XDC does not allow), used in implementation only: the
# cells it looks up exist in the synthesized netlist.
#
# The receive crossings (rx_cdc in omdc_card_core): the same rules as the
# out-of-context hw/syn/omdc_card_ooc.xdc, with the clocks taken from the
# crossing registers (the IP generates the clocks; their names are not fixed).
# Only with -xilinx_mac (otherwise there is no rx_cdc: RX_SYNC = 1).
if {[llength [get_pins -quiet -hierarchical -filter {NAME =~ *u_core/*u_cdc_a/rbin_reg[0]/C}]]} {
  set clk_core [get_clocks -of_objects [get_pins -hierarchical -filter {NAME =~ *u_core/*u_cdc_a/rbin_reg[0]/C}]]
  set clk_a    [get_clocks -of_objects [get_pins -hierarchical -filter {NAME =~ *u_core/*u_cdc_a/wbin_reg[0]/C}]]
  set clk_b    [get_clocks -of_objects [get_pins -hierarchical -filter {NAME =~ *u_core/*u_cdc_b/wbin_reg[0]/C}]]
  set period   [get_property PERIOD $clk_core]
  foreach {from to} [list $clk_a $clk_core $clk_core $clk_a $clk_b $clk_core $clk_core $clk_b] {
    set_max_delay -datapath_only -from $from -to $to $period
  }
  set_bus_skew -from [get_cells -hier -filter {NAME =~ *u_cdc_*/wgray_reg*}] \
               -to   [get_cells -hier -filter {NAME =~ *u_cdc_*/wg_s1_reg*}] 1.5
  set_bus_skew -from [get_cells -hier -filter {NAME =~ *u_cdc_*/rgray_reg*}] \
               -to   [get_cells -hier -filter {NAME =~ *u_cdc_*/rg_s1_reg*}] 1.5
}

# PCS/PMA-only shell, 64-bit XGMII: xgmii_gear's crossing (MII clock -> core
# clock). The core clock is 2 x the MII clock from one MMCM, so the two are
# related and would be timed as synchronous; the crossing is designed as
# asynchronous (Gray pointers through two flip-flops, distributed RAM read a
# pointer synchronization later): bound its paths by one core clock period
# instead, between the gear's registers only.
set gw [get_cells -quiet -hier -filter {NAME =~ *u_gear/wgray_reg*}]
if {[llength $gw]} {
  set clk_m [get_clocks -of_objects [get_pins -hierarchical -filter {NAME =~ *mac_a*u_gear/wbin_reg[0]/C}]]
  set clk_c [get_clocks -of_objects [get_pins -hierarchical -filter {NAME =~ *mac_a*u_gear/rbin_reg[0]/C}]]
  set pc    [get_property PERIOD $clk_c]
  set_max_delay -datapath_only -from $gw -to [get_cells -hier -filter {NAME =~ *u_gear/wg_s1_reg*}] $pc
  set_max_delay -datapath_only -from [get_cells -hier -filter {NAME =~ *u_gear/rgray_reg*}] \
                -to [get_cells -hier -filter {NAME =~ *u_gear/rg_s1_reg*}] $pc
  set_max_delay -datapath_only -from [get_cells -hier -filter {NAME =~ *u_gear/mem_reg*}] \
                -to [get_cells -hier -filter {NAME =~ *u_gear/word_reg*}] $pc
  set_bus_skew -from $gw -to [get_cells -hier -filter {NAME =~ *u_gear/wg_s1_reg*}] [expr {$pc / 2}]
  set_bus_skew -from [get_cells -hier -filter {NAME =~ *u_gear/rgray_reg*}] \
               -to [get_cells -hier -filter {NAME =~ *u_gear/rg_s1_reg*}] [expr {$pc / 2}]
}

# arst feeds the reset synchronizers (rst_sync) only.
set_false_path -to [get_pins -quiet -hierarchical -filter {NAME =~ *u_core/u_rst*/s_reg*/PRE}]
# ... and the receive MACs' reset synchronizers (xgmii_rx_bd, PCS/PMA-only shell).
set rs_pre [get_pins -quiet -hierarchical -filter {NAME =~ *mac_*/rs*_reg*/PRE}]
if {[llength $rs_pre]} { set_false_path -to $rs_pre }
