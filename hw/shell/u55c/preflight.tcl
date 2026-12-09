# Read-only checks before the first run of create_shell.tcl, and the real
# names of everything create_shell.tcl marks [verify]:
#
#   vivado -mode batch -source hw/shell/u55c/preflight.tcl
#
# Builds nothing that is used later: a scratch project (build-vivado/preflight/
# proj, overwritten each run) with the U55C board part
# and a scratch block design holding one instance of each IP the shell uses,
# configured as the shell configures it. Writes to build-vivado/preflight/:
#   summary.txt         Vivado version, part, board part, board interfaces,
#                       each IP found / missing, its version and license state
#   <ip>_config.txt     every CONFIG.* property with its value (report_property)
#   <ip>_pins.txt       every pin and interface pin: name, direction, width
# with the Ethernet subsystem twice: PCS/PMA only (eth_pcs_*) and MAC+PCS/PMA
# (eth_mac_*). Errors in one IP are reported in summary.txt and the script
# goes on to the next.
set root [file normalize [file join [file dirname [info script]] ../../..]]
set out  [file join $root build-vivado preflight]
file mkdir $out
set sum [open [file join $out summary.txt] w]
proc say {msg} { global sum; puts $msg; puts $sum $msg; flush $sum }

say "Vivado: [version -short]"
set part xcu55c-fsvh2892-2L-e
say "part $part: [expr {[llength [get_parts -quiet $part]] ? {available} : {MISSING (install the UltraScale+ device support)}}]"
set bps [lsort [get_board_parts -quiet *au55c*]]
say "U55C board parts: [expr {[llength $bps] ? $bps : {NONE (install the U55C board files: Vivado store / XilinxBoardStore)}}]"

create_project preflight [file join $out proj] -part $part -force
if {[llength $bps]} {
  set_property board_part [lindex $bps end] [current_project]
  say "board interfaces: [lsort [get_board_part_interfaces -quiet]]"
}
create_bd_design preflight

# one IP: create, configure (each setting on its own, failures listed), dump
proc probe {name vlnv settings} {
  global out
  set def [lindex [lsort [get_ipdefs -quiet -all ${vlnv}:*]] end]
  if {$def eq ""} { say "$name ($vlnv): NOT FOUND"; return }
  set lic [get_property -quiet IS_LICENSED $def]
  say "$name: [get_property VLNV $def][expr {$lic ne {} ? " licensed=$lic" : {}}]"
  if {[catch {create_bd_cell -type ip -vlnv [get_property VLNV $def] $name} err]} {
    say "  create failed: $err"; return
  }
  foreach {k v} $settings {
    if {[catch {set_property $k $v [get_bd_cells $name]} err]} {
      say "  $k = $v REJECTED: [lindex [split $err \n] 0]"
    }
  }
  report_property -file [file join $out ${name}_config.txt] [get_bd_cells $name] CONFIG.*
  set f [open [file join $out ${name}_pins.txt] w]
  foreach p [lsort [get_bd_pins -quiet $name/*]] {
    set l [get_property -quiet LEFT $p]; set r [get_property -quiet RIGHT $p]
    puts $f [format "%-40s %-4s %s" [get_property NAME $p] [get_property DIR $p] \
      [expr {$l eq {} ? 1 : abs($l - $r) + 1}]]
  }
  foreach p [lsort [get_bd_intf_pins -quiet $name/*]] {
    puts $f [format "%-40s intf %s %s" [get_property NAME $p] [get_property MODE $p] [get_property VLNV $p]]
  }
  close $f
}

set eth_common [list CONFIG.NUM_OF_CORES {2} CONFIG.LINE_RATE {10} CONFIG.BASE_R_KR {BASE-R} \
  CONFIG.INCLUDE_AXI4_INTERFACE {0} CONFIG.GT_REF_CLK_FREQ {161.1328125} \
  CONFIG.ETHERNET_BOARD_INTERFACE {qsfp0_4x} CONFIG.DIFFCLK_BOARD_INTERFACE {qsfp0_161mhz}]
probe eth_pcs_32 xilinx.com:ip:xxv_ethernet [concat [list CONFIG.CORE {Ethernet PCS/PMA 32-bit}] $eth_common]
probe eth_pcs_64 xilinx.com:ip:xxv_ethernet [concat [list CONFIG.CORE {Ethernet PCS/PMA 64-bit}] $eth_common]
probe eth_mac    xilinx.com:ip:xxv_ethernet [concat [list CONFIG.CORE {Ethernet MAC+PCS/PMA 32-bit} \
  CONFIG.DATA_PATH_INTERFACE {AXI Stream}] $eth_common]
probe pcie xilinx.com:ip:xdma [list CONFIG.functional_mode {AXI_Bridge} CONFIG.mode_selection {Advanced} \
  CONFIG.PCIE_BOARD_INTERFACE {pci_express_x16} CONFIG.SYS_RST_N_BOARD_INTERFACE {pcie_perstn} \
  CONFIG.pl_link_cap_max_link_width {X16} CONFIG.pl_link_cap_max_link_speed {8.0_GT/s} \
  CONFIG.axi_data_width {512_bit} CONFIG.axisten_freq {250} CONFIG.axilite_master_en {true} \
  CONFIG.axilite_master_size {4} CONFIG.axilite_master_scale {Kilobytes}]
probe hbm  xilinx.com:ip:hbm [list CONFIG.USER_HBM_DENSITY {16GB} CONFIG.USER_SAXI_01 {false} \
  CONFIG.USER_MC_ENABLE_01 {FALSE}]
probe sc   xilinx.com:ip:smartconnect [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {1} CONFIG.NUM_CLKS {2}]
probe clkw xilinx.com:ip:clk_wiz [list CONFIG.PRIM_SOURCE {No_buffer} CONFIG.PRIM_IN_FREQ {156.25} \
  CONFIG.CLKOUT1_REQUESTED_OUT_FREQ {312.5} CONFIG.USE_RESET {false} CONFIG.USE_LOCKED {false}]
probe psr  xilinx.com:ip:proc_sys_reset [list CONFIG.C_EXT_RESET_HIGH {0} CONFIG.C_AUX_RESET_HIGH {0}]
probe ila  xilinx.com:ip:system_ila [list CONFIG.C_MON_TYPE {NATIVE} CONFIG.C_NUM_OF_PROBES {2}]

# the Ethernet receive interface the shell will pick (create_shell.tcl reads
# the same width from the generated pins)
foreach v {eth_pcs_32 eth_pcs_64} {
  set p [get_bd_pins -quiet $v/rx_mii_d_0]
  if {$p eq ""} { set p [get_bd_pins -quiet $v/rx_mii_d0] }
  if {$p eq ""} {
    say "$v: no rx_mii_d_0 / rx_mii_d0 pin (see ${v}_pins.txt)"
  } else {
    say "$v: rx_mii_d width [expr {abs([get_property LEFT $p] - [get_property RIGHT $p]) + 1}]"
  }
}
# the names create_shell.tcl connects or ties, per configuration
set want(eth_pcs_64) {rx_mii_d_0 rx_mii_c_0 rx_mii_clk_0 tx_mii_clk_0 tx_mii_d_0 tx_mii_c_0
  rx_mii_reset_0 tx_mii_reset_0 stat_rx_block_lock_0 rx_clk_out_0 dclk sys_reset}
set want(eth_mac) {rx_axis_tvalid_0 rx_axis_tdata0 rx_axis_tkeep0 rx_axis_tlast_0 rx_axis_tuser_0
  tx_clk_out_0 rx_clk_out_0 rx_core_clk_0 ctl_rx_enable_0 stat_rx_block_lock_0 dclk sys_reset}
set want(pcie) {axi_aclk axi_aresetn M_AXI_LITE M_AXI_B S_AXI_B}
set want(hbm)  {AXI_00_ACLK AXI_00_ARESET_N APB_0_PCLK APB_0_PRESET_N HBM_REF_CLK_0 SAXI_00}
foreach c [array names want] {
  if {[get_bd_cells -quiet $c] eq ""} continue
  set miss {}
  foreach n $want($c) {
    if {[get_bd_pins -quiet $c/$n] eq "" && [get_bd_intf_pins -quiet $c/$n] eq ""} { lappend miss $n }
  }
  say "$c: [expr {[llength $miss] ? "names not found: $miss" : {all names the shell uses exist}}]"
}
if {[catch {report_ip_status -file [file join $out ip_status.txt]} err]} { say "report_ip_status: $err" }
say "files in $out"
close $sum
