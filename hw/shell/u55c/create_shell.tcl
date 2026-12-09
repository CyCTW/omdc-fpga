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
# shows what to correct. Requires the U55C board files (Vivado store or
# XilinxBoardStore) for the pin assignments: no pin is placed by hand here.
#
# What it builds (docs/bringup.md step 2):
#   QSFP28 0, lanes 0 and 1 (4x10G breakout): 10G/25G Ethernet Subsystem, two
#     10GBASE-R cores, 32-bit low-latency AXI4-Stream RX -> core rx_a / rx_b
#     (each with its own RX clock); core clk = core 0's TX user clock
#     (322.265625 MHz, free-running from the QSFP reference clock).
#   PCIe Gen3 x16: XDMA in AXI bridge mode. BAR0 AXI4-Lite master ->
#     SmartConnect (clock crossing) -> core s_axi; core m_axi (512-bit writes)
#     -> SmartConnect -> the bridge's slave (AXI address = host address).
#   HBM: one pseudo channel for the price ladder (core m_axi_lad, 64-bit ->
#     SmartConnect -> 256-bit HBM port).
#   arst = PCIe user reset OR any Ethernet core not locked.
#   rx_a_ovf / rx_b_ovf -> ILA (should never pulse).
set impl 0
foreach a $argv { if {$a eq "-impl"} { set impl 1 } }
set root [file normalize [file join [file dirname [info script]] ../../..]]
set out  [file join $root build-vivado omdc_u55c]

proc cfg {cell settings} {
  if {[catch {set_property -dict $settings [get_bd_cells $cell]} err]} {
    puts "ERROR configuring $cell: $err"
    puts "Valid CONFIG properties of $cell:"
    report_property [get_bd_cells $cell] CONFIG.*
    error "fix the CONFIG names for $cell in [info script]"
  }
}

create_project omdc_u55c $out -part xcu55c-fsvh2892-2L-e -force
# [verify] board file version: get_board_parts *u55c*
set bp [lindex [lsort [get_board_parts -quiet *au55c*]] end]
if {$bp eq ""} { error "U55C board files not installed (get_board_parts *au55c*)" }
set_property board_part $bp [current_project]

set rtl [file join $root hw rtl]
add_files [glob [file join $rtl *.sv]] [file join $rtl key_hash_tab.svh] \
          [file join $root hw shell omdc_card_core_bd.v]
set_property file_type SystemVerilog [get_files -filter {FILE_TYPE == Verilog} *.sv]
set_property include_dirs $rtl [current_fileset]
set_property top omdc_card_core_bd [current_fileset]
update_compile_order -fileset sources_1

create_bd_design omdc_shell
create_bd_cell -type module -reference omdc_card_core_bd core

# ---------------------------------------------------------------- Ethernet
create_bd_cell -type ip -vlnv xilinx.com:ip:xxv_ethernet eth
cfg eth [list \
  CONFIG.NUM_OF_CORES {2} \
  CONFIG.LINE_RATE {10} \
  CONFIG.BASE_R_KR {BASE-R} \
  CONFIG.CORE {Ethernet MAC+PCS/PMA 32-bit} \
  CONFIG.DATA_PATH_INTERFACE {AXI Stream} \
  CONFIG.INCLUDE_AXI4_INTERFACE {0} \
  CONFIG.ENABLE_PIPELINE_REG {1} \
  CONFIG.GT_REF_CLK_FREQ {161.1328125} \
  CONFIG.ETHERNET_BOARD_INTERFACE {qsfp0_4x} \
  CONFIG.DIFFCLK_BOARD_INTERFACE {qsfp0_161mhz} ]
apply_bd_automation -rule xilinx.com:bd_rule:board -config {Board_Interface {qsfp0_4x}} [get_bd_intf_pins eth/gt_serial_port]
apply_bd_automation -rule xilinx.com:bd_rule:board -config {Board_Interface {qsfp0_161mhz}} [get_bd_intf_pins eth/gt_ref_clk]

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
  CONFIG.axisten_freq {250} \
  CONFIG.axilite_master_en {true} \
  CONFIG.axilite_master_size {4} \
  CONFIG.axilite_master_scale {Kilobytes} ]
apply_bd_automation -rule xilinx.com:bd_rule:xdma -config {} [get_bd_cells pcie]

# ---------------------------------------------------------------- HBM (price ladder)
create_bd_cell -type ip -vlnv xilinx.com:ip:hbm hbm
cfg hbm [list \
  CONFIG.USER_HBM_DENSITY {16GB} \
  CONFIG.USER_SWITCH_ENABLE_00 {FALSE} \
  CONFIG.USER_MC_ENABLE_01 {FALSE} ]
# [verify] HBM reference and APB clocks: board clock "hbm_clk" / a 100 MHz clock
apply_bd_automation -rule xilinx.com:bd_rule:board -config {Board_Interface {hbm_clk}} [get_bd_pins hbm/HBM_REF_CLK_0]

# ---------------------------------------------------------------- interconnect
create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect sc_ctl
create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect sc_rec
create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect sc_lad
foreach sc {sc_ctl sc_rec sc_lad} { cfg $sc [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {1} CONFIG.NUM_CLKS {2}] }

connect_bd_intf_net [get_bd_intf_pins pcie/M_AXI_LITE]  [get_bd_intf_pins sc_ctl/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins sc_ctl/M00_AXI]   [get_bd_intf_pins core/s_axi]
connect_bd_intf_net [get_bd_intf_pins core/m_axi]       [get_bd_intf_pins sc_rec/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins sc_rec/M00_AXI]   [get_bd_intf_pins pcie/S_AXI_B]
connect_bd_intf_net [get_bd_intf_pins core/m_axi_lad]   [get_bd_intf_pins sc_lad/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins sc_lad/M00_AXI]   [get_bd_intf_pins hbm/SAXI_00]

# ---------------------------------------------------------------- clocks and reset
# Core clock: Ethernet core 0's TX user clock (not an RX clock).
connect_bd_net [get_bd_pins eth/tx_clk_out_0] [get_bd_pins core/clk] \
  [get_bd_pins sc_ctl/aclk1] [get_bd_pins sc_rec/aclk] [get_bd_pins sc_lad/aclk]
connect_bd_net [get_bd_pins pcie/axi_aclk] [get_bd_pins sc_ctl/aclk] [get_bd_pins sc_rec/aclk1]
connect_bd_net [get_bd_pins eth/rx_clk_out_0] [get_bd_pins core/rx_a_clk]
connect_bd_net [get_bd_pins eth/rx_clk_out_1] [get_bd_pins core/rx_b_clk]
# [verify] HBM AXI clock: sc_lad's second clock = the HBM port clock (AXI_00_ACLK)
connect_bd_net [get_bd_pins hbm/AXI_00_ACLK] [get_bd_pins sc_lad/aclk1]

# RX streams (no TREADY). [verify] xxv RX port names / TUSER = bad frame.
foreach {c l} {0 a 1 b} {
  connect_bd_net [get_bd_pins eth/rx_axis_tvalid_$c] [get_bd_pins core/rx_${l}_tvalid]
  connect_bd_net [get_bd_pins eth/rx_axis_tdata$c]   [get_bd_pins core/rx_${l}_tdata]
  connect_bd_net [get_bd_pins eth/rx_axis_tkeep$c]   [get_bd_pins core/rx_${l}_tkeep]
  connect_bd_net [get_bd_pins eth/rx_axis_tlast_$c]  [get_bd_pins core/rx_${l}_tlast]
  connect_bd_net [get_bd_pins eth/rx_axis_tuser_$c]  [get_bd_pins core/rx_${l}_tuser]
}

# arst = !axi_aresetn | !block_lock_0 | !block_lock_1
create_bd_cell -type ip -vlnv xilinx.com:ip:xlconcat lock_cat
cfg lock_cat [list CONFIG.NUM_PORTS {3}]
create_bd_cell -type inline_hdl -vlnv xilinx.com:inline_hdl:ilreduced_logic not_all
cfg not_all [list CONFIG.C_OPERATION {nand} CONFIG.C_SIZE {3}]
connect_bd_net [get_bd_pins pcie/axi_aresetn]                  [get_bd_pins lock_cat/In0]
connect_bd_net [get_bd_pins eth/stat_rx_block_lock_0]           [get_bd_pins lock_cat/In1]
connect_bd_net [get_bd_pins eth/stat_rx_block_lock_1]           [get_bd_pins lock_cat/In2]
connect_bd_net [get_bd_pins lock_cat/dout] [get_bd_pins not_all/Op1]
connect_bd_net [get_bd_pins not_all/Res]   [get_bd_pins core/arst]
# SmartConnect resets: [verify] synchronize to each clock with proc_sys_reset if needed
connect_bd_net [get_bd_pins pcie/axi_aresetn] [get_bd_pins sc_ctl/aresetn] [get_bd_pins sc_rec/aresetn] \
  [get_bd_pins sc_lad/aresetn]

# Debug: the crossings' overflow pulses (never expected) on an ILA in each RX clock.
foreach l {a b} {
  create_bd_cell -type ip -vlnv xilinx.com:ip:system_ila ila_$l
  cfg ila_$l [list CONFIG.C_MON_TYPE {NATIVE} CONFIG.C_NUM_OF_PROBES {1}]
  connect_bd_net [get_bd_pins core/rx_${l}_ovf] [get_bd_pins ila_$l/probe0]
  connect_bd_net [get_bd_pins core/rx_${l}_clk] [get_bd_pins ila_$l/clk]
}

# ---------------------------------------------------------------- addresses
assign_bd_address
# BAR0 window for the registers: 4 KiB at AXI address 0 of the AXI-Lite master.
# The records' AXI address is the host address: the bridge's slave window must
# cover the whole 64-bit space (address translation 0). [verify] in the XDMA
# BAR / AXI-to-PCIe translation settings.
validate_bd_design
save_bd_design

make_wrapper -files [get_files omdc_shell.bd] -top
add_files -norecurse [file join $out omdc_u55c.gen sources_1 bd omdc_shell hdl omdc_shell_wrapper.v]
set_property top omdc_shell_wrapper [current_fileset]
add_files -fileset constrs_1 [file join $root hw shell u55c omdc_u55c.xdc]

if {$impl} {
  launch_runs impl_1 -to_step write_bitstream -jobs 8
  wait_on_run impl_1
  open_run impl_1
  report_timing_summary -max_paths 20 -file [file join $out timing_impl.rpt]
  report_utilization -hierarchical -file [file join $out util_impl.rpt]
  report_cdc -details -file [file join $out cdc_impl.rpt]
}
