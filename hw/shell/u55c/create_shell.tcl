# Board shell for the Alveo U55C: a Vivado block design around the OMD-C core
# (hw/shell/omdc_card_core_bd.v), then synthesis, implementation and a bitstream.
#
#   vivado -mode batch -source hw/shell/u55c/create_shell.tcl -tclargs [-impl]
#
# STATUS: DRAFT, NEVER RUN. Written without Vivado; the IP configuration names
# below (CONFIG.*) and the board interface names follow the IP and board-file
# conventions but are unverified for any particular Vivado / IP / board-file
# version. Every IP is configured through `cfg`: if Vivado rejects a setting it
# prints the IP's real CONFIG names and values and stops, so the first run
# shows what to correct; a missing pin (`pin`/`ipin`) likewise lists the
# cell's real pins. The MAC's ctl_* inputs are tied with `tie`, which reports
# (WARNING) and skips names the IP version does not have: read those warnings.
# Requires the U55C board files (Vivado store or
# XilinxBoardStore) for the pin assignments: no pin is placed by hand here.
#
# What it builds (docs/bringup.md step 2):
#   QSFP28 0, lanes 0 and 1 (4x10G breakout): 10G/25G Ethernet Subsystem, two
#     10GBASE-R cores. Default: BASE-R PCS/PMA only (no MAC license); its XGMII
#     receive bus (64-bit at 156.25 MHz as PG210 documents it, or 32-bit; the
#     width is read from the generated pins) -> xgmii64_rx_bd / xgmii_rx_bd
#     (hw/rtl/xgmii_gear.sv, xgmii_rx.sv) -> core rx_a / rx_b in the core
#     clock (RX_SYNC = 1); core clk = 2 x the TX MII clock (MMCM, 312.5 MHz)
#     for 64-bit. With -xilinx_mac: the subsystem's 32-bit low-latency MAC,
#     AXI4-Stream RX -> core rx_a / rx_b through rx_cdc (each its own RX
#     clock), core clk = core 0's TX user clock (322.265625 MHz).
#   PCIe Gen3 x16: XDMA in AXI bridge mode. BAR0 AXI4-Lite master ->
#     SmartConnect (clock crossing) -> core s_axi; core m_axi (512-bit writes)
#     -> SmartConnect -> the bridge's slave (AXI address = host address).
#   HBM: one pseudo channel for the price ladder (core m_axi_lad, 64-bit ->
#     SmartConnect -> 256-bit HBM port, all in the core clock).
#   A free-running 100 MHz from the board's system clock: Ethernet dclk, HBM
#     APB, power-on reset.
#   arst = PCIe user reset OR any Ethernet core not locked.
#   rx_a_ovf / rx_b_ovf -> ILA (should never pulse).
# -xilinx_mac: use the subsystem's own MAC (a separately licensed feature,
# EF-DI-25GEMAC) instead of BASE-R PCS/PMA only (included with Vivado) plus
# this repository's receive MAC hw/rtl/xgmii_rx.sv (the default).
set impl 0
set xmac 0
foreach a $argv {
  if {$a eq "-impl"} { set impl 1 }
  if {$a eq "-xilinx_mac"} { set xmac 1 }
}
set root [file normalize [file join [file dirname [info script]] ../../..]]
set out  [file join $root build-vivado omdc_u55c]

# Configure an IP; on a rejected name, list the IP's real CONFIG names and stop.
proc cfg {cell settings} {
  if {[catch {set_property -dict $settings [get_bd_cells $cell]} err]} {
    puts "ERROR configuring $cell: $err"
    puts "Valid CONFIG properties of $cell:"
    report_property [get_bd_cells $cell] CONFIG.*
    error "fix the CONFIG names for $cell in [info script]"
  }
}
# Optional settings (one at a time): a name the IP does not have is reported and skipped.
proc cfg_soft {cell settings} {
  foreach {k v} $settings {
    if {[catch {set_property $k $v [get_bd_cells $cell]} err]} {
      puts "WARNING: $cell: $k not set ($err)"
    }
  }
}
# The first of the candidate (interface) pins that exists; else list the cell's pins and stop.
proc pin_of {kind cell cands} {
  set get [expr {$kind eq "intf" ? "get_bd_intf_pins" : "get_bd_pins"}]
  foreach n $cands {
    set p [$get -quiet $cell/$n]
    if {$p ne ""} { return $p }
  }
  puts "ERROR: $cell has none of the pins: $cands. Its pins:"
  foreach p [lsort [$get -quiet $cell/*]] { puts "  $p" }
  error "fix the pin names for $cell in [info script]"
}
proc pin  {cell args} { return [pin_of net  $cell $args] }
proc ipin {cell args} { return [pin_of intf $cell $args] }
# Drive an input pin with a constant (width from the pin). A pin the IP does not
# have is reported and skipped: the control inputs differ between IP versions.
proc tie {cell name value} {
  set p [get_bd_pins -quiet $cell/$name]
  if {$p eq ""} { puts "WARNING: $cell/$name does not exist, not tied"; return }
  if {[llength [get_bd_nets -quiet -of_objects $p]]} { puts "WARNING: $cell/$name already connected"; return }
  set l [get_property LEFT $p]
  set w [expr {$l eq "" ? 1 : abs($l - [get_property RIGHT $p]) + 1}]
  # value: a number, "ones" (all bits 1) or "idle" (XGMII idle 07 in every byte)
  if {$value eq "ones"} { set value 0x[string repeat F [expr {($w + 3) / 4}]] }
  if {$value eq "idle"} { set value 0x[string repeat 07 [expr {$w / 8}]] }
  set k [create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant k_${cell}_$name]
  set_property -dict [list CONFIG.CONST_WIDTH $w CONFIG.CONST_VAL $value] $k
  connect_bd_net [get_bd_pins $k/dout] $p
}

create_project omdc_u55c $out -part xcu55c-fsvh2892-2L-e -force
# [verify] board file version: get_board_parts *u55c*
set bp [lindex [lsort [get_board_parts -quiet *au55c*]] end]
if {$bp eq ""} { error "U55C board files not installed (get_board_parts *au55c*)" }
set_property board_part $bp [current_project]

set rtl [file join $root hw rtl]
add_files [glob [file join $rtl *.sv]] [file join $rtl key_hash_tab.svh] \
          [file join $root hw shell omdc_card_core_bd.v] [file join $root hw shell xgmii_rx_bd.v]
set_property file_type SystemVerilog [get_files -filter {FILE_TYPE == Verilog} *.sv]
set_property include_dirs $rtl [current_fileset]
set_property top omdc_card_core_bd [current_fileset]
update_compile_order -fileset sources_1

create_bd_design omdc_shell
create_bd_cell -type module -reference omdc_card_core_bd core

# ---------------------------------------------------------------- free-running 100 MHz
# For the Ethernet DRP/init clock (dclk), the HBM APB clock and the power-on
# reset. [verify] the board interface name: the first *sysclk* interface of the
# board file is used; all interfaces are listed if there is none.
set bis [get_board_part_interfaces -quiet]
set sysclk [lindex [lsort [lsearch -all -inline -glob $bis *sysclk*]] 0]
if {$sysclk eq ""} {
  puts "Board interfaces: [lsort $bis]"
  error "no *sysclk* board interface: set sysclk in [info script]"
}
create_bd_cell -type ip -vlnv xilinx.com:ip:clk_wiz clk100
cfg clk100 [list CONFIG.CLK_IN1_BOARD_INTERFACE $sysclk CONFIG.CLKOUT1_REQUESTED_OUT_FREQ {100} \
  CONFIG.USE_RESET {false}]
apply_bd_automation -rule xilinx.com:bd_rule:board -config [list Board_Interface $sysclk] \
  [ipin clk100 CLK_IN1_D]
set c100 [pin clk100 clk_out1]
create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset rst100
connect_bd_net $c100 [pin rst100 slowest_sync_clk]
connect_bd_net [pin clk100 locked] [pin rst100 dcm_locked]
# All reset inputs of the proc_sys_resets are active low and driven explicitly
# (an open input reads 0 = held in reset).
proc psr_inputs {cell} {
  cfg_soft $cell [list CONFIG.C_EXT_RESET_HIGH {0} CONFIG.C_AUX_RESET_HIGH {0}]
  tie $cell aux_reset_in 1
  tie $cell mb_debug_sys_rst 0
}
psr_inputs rst100
tie rst100 ext_reset_in 1

# ---------------------------------------------------------------- Ethernet
create_bd_cell -type ip -vlnv xilinx.com:ip:xxv_ethernet eth
cfg eth [list \
  CONFIG.NUM_OF_CORES {2} \
  CONFIG.LINE_RATE {10} \
  CONFIG.BASE_R_KR {BASE-R} \
  CONFIG.CORE [expr {$xmac ? {Ethernet MAC+PCS/PMA 32-bit} : {Ethernet PCS/PMA 32-bit}}] \
  CONFIG.INCLUDE_AXI4_INTERFACE {0} \
  CONFIG.ENABLE_PIPELINE_REG {1} \
  CONFIG.GT_REF_CLK_FREQ {161.1328125} \
  CONFIG.ETHERNET_BOARD_INTERFACE {qsfp0_4x} \
  CONFIG.DIFFCLK_BOARD_INTERFACE {qsfp0_161mhz} ]
if {$xmac} { cfg eth [list CONFIG.DATA_PATH_INTERFACE {AXI Stream}] }
# [verify] no RX FIFO (lowest latency): rx_core_clk must then be the core's own
# rx_clk_out (PG210). If the IP has the RX FIFO, drive it from tx_clk_out_0.
cfg_soft eth [list CONFIG.INCLUDE_USER_FIFO {0}]
apply_bd_automation -rule xilinx.com:bd_rule:board -config {Board_Interface {qsfp0_4x}} [ipin eth gt_serial_port]
apply_bd_automation -rule xilinx.com:bd_rule:board -config {Board_Interface {qsfp0_161mhz}} [ipin eth gt_ref_clk]
connect_bd_net $c100 [pin eth dclk]
connect_bd_net [pin rst100 peripheral_reset] [pin eth sys_reset]
# Without the AXI4-Lite interface the MAC is set by ctl_* inputs (PG210); left
# open they read 0 and the receiver stays disabled. A name the IP version does
# not have is reported (WARNING) and skipped: check those against PG210.
foreach c {0 1} {
  if {[get_bd_pins -quiet eth/rx_core_clk_$c] ne ""} {
    connect_bd_net [pin eth rx_clk_out_$c] [pin eth rx_core_clk_$c]
  }
  foreach {n v} {
    ctl_rx_enable 1  ctl_rx_check_preamble 1  ctl_rx_check_sfd 1  ctl_rx_delete_fcs 1
    ctl_rx_ignore_fcs 0  ctl_rx_max_packet_len 9600  ctl_rx_min_packet_len 64
    ctl_rx_process_lfi 0  ctl_rx_custom_preamble_enable 0
    ctl_rx_test_pattern 0  ctl_rx_test_pattern_enable 0  ctl_rx_data_pattern_select 0
    ctl_tx_enable 1  ctl_tx_fcs_ins_enable 1  ctl_tx_ignore_fcs 0  ctl_tx_ipg_value 12
    ctl_tx_send_lfi 0  ctl_tx_send_rfi 0  ctl_tx_send_idle 0  ctl_tx_custom_preamble_enable 0
    ctl_tx_test_pattern 0  ctl_tx_test_pattern_enable 0  ctl_tx_data_pattern_select 0
    ctl_tx_test_pattern_seed_a 0  ctl_tx_test_pattern_seed_b 0  ctl_tx_test_pattern_select 0
    gt_loopback_in 0  rxoutclksel_in 5  txoutclksel_in 5
    rx_reset 0  tx_reset 0  gtwiz_reset_tx_datapath 0  gtwiz_reset_rx_datapath 0
    tx_axis_tvalid 0  tx_axis_tdata 0  tx_axis_tkeep 0  tx_axis_tlast 0  tx_axis_tuser 0
    tx_preamblein 0
  } { tie eth ${n}_$c $v }
  # the data buses are named without the underscore in some versions (rx_axis_tdata0)
  tie eth tx_axis_tdata$c 0
  tie eth tx_axis_tkeep$c 0
}

# Receive interface: "axis" (the subsystem's MAC, -xilinx_mac), or the PCS's
# XGMII bus, 64-bit (PG210's documented rx_mii_d[63:0], 156.25 MHz for 10G:
# xgmii64_rx_bd crosses it into the core clock) or 32-bit (xgmii_rx_bd).
if {$xmac} {
  set mii axis
} else {
  set p [pin eth rx_mii_d_0 rx_mii_d0]
  set mii [expr {abs([get_property LEFT $p] - [get_property RIGHT $p]) + 1}]
  if {$mii != 64 && $mii != 32} { error "rx_mii_d of width $mii: neither 64 nor 32" }
  puts "PCS/PMA only: $mii-bit XGMII"
  # [verify] the MII clock pins: the receive MII clock is an input of the
  # subsystem (PG210: "rx_mii_clk ... must be within 100 ppm"; the receive
  # clock-compensation FIFO is inside the PCS), driven here by the free-running
  # TX MII clock; the TX MII bus sends idles (the card never transmits).
  set miiclk [pin eth tx_mii_clk_0 tx_mii_clk0 tx_clk_out_0]
  foreach c {0 1} {
    connect_bd_net $miiclk [pin eth rx_mii_clk_$c rx_mii_clk$c]
    tie eth tx_mii_d_$c idle
    tie eth tx_mii_c_$c ones
    tie eth rx_mii_reset_$c 0
    tie eth tx_mii_reset_$c 0
  }
  # the core reads its receive streams in its own clock (no rx_cdc)
  cfg core [list CONFIG.RX_SYNC {1}]
}

# ---------------------------------------------------------------- PCIe
create_bd_cell -type ip -vlnv xilinx.com:ip:xdma pcie
cfg pcie [list \
  CONFIG.functional_mode {AXI_Bridge} \
  CONFIG.mode_selection {Advanced} \
  CONFIG.PCIE_BOARD_INTERFACE {pci_express_x16} \
  CONFIG.SYS_RST_N_BOARD_INTERFACE {pcie_perstn} \
  CONFIG.pl_link_cap_max_link_width {X16} \
  CONFIG.pl_link_cap_max_link_speed {8.0_GT/s} \
  CONFIG.axi_data_width {512_bit} \
  CONFIG.axisten_freq {250} ]
# A 4 KiB AXI-Lite master for BAR0 where the bridge mode has one; otherwise
# BAR0 goes through the bridge's AXI master (M_AXI_B), which the SmartConnect
# converts to AXI4-Lite. [verify] the BAR0 size and its AXI translation.
cfg_soft pcie [list CONFIG.axilite_master_en {true} CONFIG.axilite_master_size {4} \
  CONFIG.axilite_master_scale {Kilobytes}]
apply_bd_automation -rule xilinx.com:bd_rule:xdma -config {} [get_bd_cells pcie]
set pclk  [pin pcie axi_aclk]
set prstn [pin pcie axi_aresetn]

# ---------------------------------------------------------------- core clock domain
# Free-running, never a recovered RX clock (it stops when its link drops):
#   axis: Ethernet core 0's TX user clock (322.27 MHz);
#   64-bit XGMII: 2 x the MII clock from an MMCM (312.5 MHz; xgmii_gear needs
#     at least twice the MII clock: one source makes it exactly twice);
#   32-bit XGMII: the MII clock itself.
switch -- $mii {
  axis { set cclk [pin eth tx_clk_out_0] }
  32   { set cclk $miiclk }
  64 {
    create_bd_cell -type ip -vlnv xilinx.com:ip:clk_wiz core_mmcm
    cfg core_mmcm [list CONFIG.PRIM_SOURCE {No_buffer} CONFIG.PRIM_IN_FREQ {156.25} \
      CONFIG.CLKOUT1_REQUESTED_OUT_FREQ {312.5} CONFIG.USE_RESET {false} CONFIG.USE_LOCKED {false}]
    connect_bd_net $miiclk [pin core_mmcm clk_in1]
    set cclk [pin core_mmcm clk_out1]
  }
}
create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset rst_core
connect_bd_net $cclk [pin rst_core slowest_sync_clk]
connect_bd_net [pin rst100 peripheral_aresetn] [pin rst_core ext_reset_in]
tie rst_core dcm_locked 1
psr_inputs rst_core
set crstn [pin rst_core peripheral_aresetn]

# ---------------------------------------------------------------- HBM (price ladder)
create_bd_cell -type ip -vlnv xilinx.com:ip:hbm hbm
cfg hbm [list CONFIG.USER_HBM_DENSITY {16GB}]
# Only pseudo channel 0 (SAXI_00) is used: the other ports and controllers off.
set off {}
for {set i 1} {$i < 32} {incr i} { lappend off CONFIG.USER_SAXI_[format %02d $i] {false} }
for {set i 1} {$i < 16} {incr i} { lappend off CONFIG.USER_MC_ENABLE_[format %02d $i] {FALSE} }
cfg_soft hbm $off
# HBM AXI port in the core clock (AXI_00_ACLK is an input of the HBM IP; at most
# 450 MHz), so the ladder needs no clock crossing.
connect_bd_net $cclk [pin hbm AXI_00_ACLK]
connect_bd_net $crstn [pin hbm AXI_00_ARESET_N]
connect_bd_net $c100 [pin hbm APB_0_PCLK]
connect_bd_net [pin rst100 peripheral_aresetn] [pin hbm APB_0_PRESET_N]
# [verify] HBM reference clock: the board's hbm_clk interface if it has one,
# else the 100 MHz (HBM_REF_CLK needs a clean 100 MHz; check the IP's setting).
if {[catch {apply_bd_automation -rule xilinx.com:bd_rule:board -config {Board_Interface {hbm_clk}} \
             [pin hbm HBM_REF_CLK_0]} err]} {
  puts "WARNING: hbm_clk board interface not applied ($err); HBM_REF_CLK_0 from clk100"
  connect_bd_net $c100 [pin hbm HBM_REF_CLK_0]
}
foreach n {HBM_REF_CLK_1 APB_1_PCLK} {
  if {[get_bd_pins -quiet hbm/$n] ne ""} { connect_bd_net $c100 [get_bd_pins hbm/$n] }
}
if {[get_bd_pins -quiet hbm/APB_1_PRESET_N] ne ""} {
  connect_bd_net [pin rst100 peripheral_aresetn] [get_bd_pins hbm/APB_1_PRESET_N]
}

# ---------------------------------------------------------------- interconnect
# sc_ctl: BAR0 (PCIe clock) -> core registers (core clock).
# sc_rec: core records (core clock) -> bridge slave (PCIe clock).
# sc_lad: core ladder 64-bit -> HBM 256-bit, one clock.
create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect sc_ctl
create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect sc_rec
create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect sc_lad
cfg sc_ctl [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {1} CONFIG.NUM_CLKS {2}]
cfg sc_rec [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {1} CONFIG.NUM_CLKS {2}]
cfg sc_lad [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {1} CONFIG.NUM_CLKS {1}]

connect_bd_intf_net [ipin pcie M_AXI_LITE M_AXI_B] [ipin sc_ctl S00_AXI]
connect_bd_intf_net [ipin sc_ctl M00_AXI]          [ipin core s_axi]
connect_bd_intf_net [ipin core m_axi]              [ipin sc_rec S00_AXI]
connect_bd_intf_net [ipin sc_rec M00_AXI]          [ipin pcie S_AXI_B]
connect_bd_intf_net [ipin core m_axi_lad]          [ipin sc_lad S00_AXI]
connect_bd_intf_net [ipin sc_lad M00_AXI]          [ipin hbm SAXI_00]

# ---------------------------------------------------------------- clocks and reset
connect_bd_net $cclk [pin core clk] [pin sc_ctl aclk1] [pin sc_rec aclk] [pin sc_lad aclk]
connect_bd_net $pclk [pin sc_ctl aclk] [pin sc_rec aclk1]
if {$mii eq "axis"} {
  connect_bd_net [pin eth rx_clk_out_0] [pin core rx_a_clk]
  connect_bd_net [pin eth rx_clk_out_1] [pin core rx_b_clk]
} else {
  connect_bd_net $cclk [pin core rx_a_clk] [pin core rx_b_clk]   ;# unused with RX_SYNC
}
# Each SmartConnect's reset is synchronous to its aclk.
connect_bd_net $prstn [pin sc_ctl aresetn]
connect_bd_net $crstn [pin sc_rec aresetn] [pin sc_lad aresetn]

# RX streams (no TREADY), TUSER = bad frame. [verify] the xxv RX port names.
if {$xmac} {
foreach {c l} {0 a 1 b} {
  connect_bd_net [pin eth rx_axis_tvalid_$c] [pin core rx_${l}_tvalid]
  connect_bd_net [pin eth rx_axis_tdata$c rx_axis_tdata_$c] [pin core rx_${l}_tdata]
  connect_bd_net [pin eth rx_axis_tkeep$c rx_axis_tkeep_$c] [pin core rx_${l}_tkeep]
  connect_bd_net [pin eth rx_axis_tlast_$c]  [pin core rx_${l}_tlast]
  connect_bd_net [pin eth rx_axis_tuser_$c]  [pin core rx_${l}_tuser]
}
} elseif {$mii == 64} {
# PCS/PMA only, 64-bit XGMII: xgmii64_rx_bd (async FIFO into the core clock,
# two 32-bit half-words per word, receive MAC) per port.
foreach {c l} {0 a 1 b} {
  create_bd_cell -type module -reference xgmii64_rx_bd mac_$l
  connect_bd_net $miiclk [pin mac_$l mii_clk]
  connect_bd_net [pin eth rx_mii_d_$c rx_mii_d$c] [pin mac_$l mii_d]
  connect_bd_net [pin eth rx_mii_c_$c rx_mii_c$c] [pin mac_$l mii_c]
  connect_bd_net $cclk [pin mac_$l clk]
  connect_bd_intf_net [ipin mac_$l m] [ipin core rx_$l]
}
} else {
# PCS/PMA only, 32-bit XGMII on the MII clock (= the core clock here):
# xgmii_rx_bd per port; its word valid from the PCS if it has one, else every
# cycle. [verify] the PCS port names: pin lists the core's real pins.
foreach {c l} {0 a 1 b} {
  create_bd_cell -type module -reference xgmii_rx_bd mac_$l
  connect_bd_net $cclk [pin mac_$l clk]
  connect_bd_net [pin eth rx_mii_d_$c rx_mii_d$c] [pin mac_$l pcs_d]
  connect_bd_net [pin eth rx_mii_c_$c rx_mii_c$c] [pin mac_$l pcs_c]
  set v ""
  foreach n [list rx_mii_valid_$c rx_mii_en_$c rx_mii_dv_$c] {
    if {$v eq "" && [get_bd_pins -quiet eth/$n] ne ""} { set v [get_bd_pins eth/$n] }
  }
  if {$v ne ""} { connect_bd_net $v [pin mac_$l pcs_en] } else { tie mac_$l pcs_en 1 }
  connect_bd_intf_net [ipin mac_$l m] [ipin core rx_$l]
}
}

# arst = !axi_aresetn | !block_lock_0 | !block_lock_1 (asynchronous; the core
# synchronizes it to each of its clocks)
create_bd_cell -type ip -vlnv xilinx.com:ip:xlconcat lock_cat
cfg lock_cat [list CONFIG.NUM_PORTS {3}]
create_bd_cell -type inline_hdl -vlnv xilinx.com:inline_hdl:ilreduced_logic not_all
cfg not_all [list CONFIG.C_OPERATION {nand} CONFIG.C_SIZE {3}]
connect_bd_net $prstn                          [pin lock_cat In0]
connect_bd_net [pin eth stat_rx_block_lock_0]  [pin lock_cat In1]
connect_bd_net [pin eth stat_rx_block_lock_1]  [pin lock_cat In2]
connect_bd_net [pin lock_cat dout] [pin not_all Op1]
connect_bd_net [pin not_all Res]   [pin core arst]
if {$mii ne "axis"} { connect_bd_net [pin not_all Res] [pin mac_a arst] [pin mac_b arst] }

# Debug (ILA): never expected to move.
#   axis: the crossings' overflow pulses, one ILA per RX clock;
#   XGMII: the receive MACs' error / discard counters (core clock), and for
#   64-bit the gear's discarded-word pulses (MII clock).
if {$mii eq "axis"} {
  foreach {c l} {0 a 1 b} {
    create_bd_cell -type ip -vlnv xilinx.com:ip:system_ila ila_$l
    cfg ila_$l [list CONFIG.C_MON_TYPE {NATIVE} CONFIG.C_NUM_OF_PROBES {1}]
    connect_bd_net [pin core rx_${l}_ovf] [pin ila_$l probe0]
    connect_bd_net [pin eth rx_clk_out_$c] [pin ila_$l clk]
  }
} else {
  create_bd_cell -type ip -vlnv xilinx.com:ip:system_ila ila_rx
  cfg ila_rx [list CONFIG.C_MON_TYPE {NATIVE} CONFIG.C_NUM_OF_PROBES {4} \
    CONFIG.C_PROBE0_WIDTH {32} CONFIG.C_PROBE1_WIDTH {32} CONFIG.C_PROBE2_WIDTH {32} CONFIG.C_PROBE3_WIDTH {32}]
  connect_bd_net $cclk [pin ila_rx clk]
  connect_bd_net [pin mac_a err_cnt]  [pin ila_rx probe0]
  connect_bd_net [pin mac_a drop_cnt] [pin ila_rx probe1]
  connect_bd_net [pin mac_b err_cnt]  [pin ila_rx probe2]
  connect_bd_net [pin mac_b drop_cnt] [pin ila_rx probe3]
  if {$mii == 64} {
    create_bd_cell -type ip -vlnv xilinx.com:ip:system_ila ila_mii
    cfg ila_mii [list CONFIG.C_MON_TYPE {NATIVE} CONFIG.C_NUM_OF_PROBES {2}]
    connect_bd_net $miiclk [pin ila_mii clk]
    connect_bd_net [pin mac_a mii_ovf] [pin ila_mii probe0]
    connect_bd_net [pin mac_b mii_ovf] [pin ila_mii probe1]
  }
}

# ---------------------------------------------------------------- addresses
assign_bd_address
# BAR0 window for the registers: 4 KiB at AXI address 0 of the BAR0 master.
# The records' AXI address is the host address: the bridge's slave window must
# cover the whole 64-bit space (address translation 0). [verify] in the XDMA
# BAR / AXI-to-PCIe translation settings.
foreach seg [get_bd_addr_segs -quiet -excluded] { puts "WARNING: excluded address segment $seg" }
validate_bd_design
save_bd_design

make_wrapper -files [get_files omdc_shell.bd] -top
add_files -norecurse [file join $out omdc_u55c.gen sources_1 bd omdc_shell hdl omdc_shell_wrapper.v]
set_property top omdc_shell_wrapper [current_fileset]
add_files -fileset constrs_1 [file join $root hw shell u55c omdc_u55c_timing.tcl]
set_property used_in_synthesis false [get_files omdc_u55c_timing.tcl]

if {$impl} {
  launch_runs impl_1 -to_step write_bitstream -jobs 8
  wait_on_run impl_1
  open_run impl_1
  report_timing_summary -max_paths 20 -file [file join $out timing_impl.rpt]
  report_utilization -hierarchical -file [file join $out util_impl.rpt]
  report_cdc -details -file [file join $out cdc_impl.rpt]
}
