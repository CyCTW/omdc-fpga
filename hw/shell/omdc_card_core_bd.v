// Plain-Verilog wrapper of omdc_card_core for a Vivado block design (IP
// integrator module references cannot have a SystemVerilog top). Board
// independent: the shell's block design adds this module (add_files, then
// create_bd_cell -type module -reference omdc_card_core_bd) and connects
//   rx_a / rx_b  AXI4-Stream from the two MACs' RX (no TREADY: a MAC cannot
//                wait), on rx_a_clk / rx_b_clk; TUSER = frame error;
//   s_axi        AXI4-Lite from the PCIe BAR (4 KiB, registers at offset 0;
//                writes are whole 32-bit words, WSTRB is ignored);
//   m_axi        AXI4 write-only, 512-bit: snapshot records to host memory
//                through the PCIe bridge (AXI address = host address);
//   m_axi_lad    AXI4, 64-bit: the price ladder in HBM or DDR;
// all of s_axi / m_axi / m_axi_lad on clk (free-running 322.265625 MHz, not a
// recovered RX clock); arst asynchronous, active high (PCIe user reset OR a
// MAC not locked). rx_a_ovf / rx_b_ovf (RX clocks) pulse for every receive
// beat dropped: wire them to an ILA or a counter. See docs/bringup.md step 2.
//
// Checked here only by lint (ctest omdc_card_core_bd_lint); the interface
// attributes are for Vivado's interface inference and are untested in Vivado.
/* verilator lint_off UNUSEDSIGNAL */
module omdc_card_core_bd #(
  // 1: rx_a / rx_b are already in clk (PCS/PMA-only shell with xgmii64_rx_bd);
  // rx_a_clk / rx_b_clk are then unused (connect clk)
  parameter RX_SYNC = 0
) (
  (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
  (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axi:m_axi:m_axi_lad, ASSOCIATED_RESET arst" *)
  input  wire         clk,
  (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 arst RST" *)
  (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_HIGH" *)
  input  wire         arst,
  // MAC A receive stream
  (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 rx_a_clk CLK" *)
  (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF rx_a" *)
  input  wire         rx_a_clk,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 rx_a TVALID" *)
  input  wire         rx_a_tvalid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 rx_a TDATA" *)
  input  wire [31:0]  rx_a_tdata,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 rx_a TKEEP" *)
  input  wire [3:0]   rx_a_tkeep,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 rx_a TLAST" *)
  input  wire         rx_a_tlast,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 rx_a TUSER" *)
  input  wire         rx_a_tuser,
  output wire         rx_a_ovf,
  // MAC B receive stream
  (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 rx_b_clk CLK" *)
  (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF rx_b" *)
  input  wire         rx_b_clk,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 rx_b TVALID" *)
  input  wire         rx_b_tvalid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 rx_b TDATA" *)
  input  wire [31:0]  rx_b_tdata,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 rx_b TKEEP" *)
  input  wire [3:0]   rx_b_tkeep,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 rx_b TLAST" *)
  input  wire         rx_b_tlast,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 rx_b TUSER" *)
  input  wire         rx_b_tuser,
  output wire         rx_b_ovf,
  // AXI4-Lite slave (PCIe BAR)
  input  wire [11:0]  s_axi_awaddr,
  input  wire [2:0]   s_axi_awprot,
  input  wire         s_axi_awvalid,
  output wire         s_axi_awready,
  input  wire [31:0]  s_axi_wdata,
  input  wire [3:0]   s_axi_wstrb,
  input  wire         s_axi_wvalid,
  output wire         s_axi_wready,
  output wire [1:0]   s_axi_bresp,
  output wire         s_axi_bvalid,
  input  wire         s_axi_bready,
  input  wire [11:0]  s_axi_araddr,
  input  wire [2:0]   s_axi_arprot,
  input  wire         s_axi_arvalid,
  output wire         s_axi_arready,
  output wire [31:0]  s_axi_rdata,
  output wire [1:0]   s_axi_rresp,
  output wire         s_axi_rvalid,
  input  wire         s_axi_rready,
  // AXI4 write-only master, 512-bit (snapshot records -> host memory)
  (* X_INTERFACE_PARAMETER = "READ_WRITE_MODE WRITE_ONLY" *)
  output wire [63:0]  m_axi_awaddr,
  output wire [7:0]   m_axi_awlen,
  output wire [2:0]   m_axi_awsize,
  output wire [1:0]   m_axi_awburst,
  output wire [3:0]   m_axi_awcache,
  output wire [2:0]   m_axi_awprot,
  output wire         m_axi_awvalid,
  input  wire         m_axi_awready,
  output wire [511:0] m_axi_wdata,
  output wire [63:0]  m_axi_wstrb,
  output wire         m_axi_wlast,
  output wire         m_axi_wvalid,
  input  wire         m_axi_wready,
  input  wire [1:0]   m_axi_bresp,
  input  wire         m_axi_bvalid,
  output wire         m_axi_bready,
  // AXI4 master, 64-bit (price ladder: HBM pseudo channel / DDR)
  output wire [63:0]  m_axi_lad_araddr,
  output wire [7:0]   m_axi_lad_arlen,
  output wire [2:0]   m_axi_lad_arsize,
  output wire [1:0]   m_axi_lad_arburst,
  output wire [3:0]   m_axi_lad_arcache,
  output wire [2:0]   m_axi_lad_arprot,
  output wire         m_axi_lad_arvalid,
  input  wire         m_axi_lad_arready,
  input  wire [63:0]  m_axi_lad_rdata,
  input  wire [1:0]   m_axi_lad_rresp,
  input  wire         m_axi_lad_rlast,
  input  wire         m_axi_lad_rvalid,
  output wire         m_axi_lad_rready,
  output wire [63:0]  m_axi_lad_awaddr,
  output wire [7:0]   m_axi_lad_awlen,
  output wire [2:0]   m_axi_lad_awsize,
  output wire [1:0]   m_axi_lad_awburst,
  output wire [3:0]   m_axi_lad_awcache,
  output wire [2:0]   m_axi_lad_awprot,
  output wire         m_axi_lad_awvalid,
  input  wire         m_axi_lad_awready,
  output wire [63:0]  m_axi_lad_wdata,
  output wire [7:0]   m_axi_lad_wstrb,
  output wire         m_axi_lad_wlast,
  output wire         m_axi_lad_wvalid,
  input  wire         m_axi_lad_wready,
  input  wire [1:0]   m_axi_lad_bresp,
  input  wire         m_axi_lad_bvalid,
  output wire         m_axi_lad_bready,
  output wire [63:0]  now_ns          // the core's ns clock (e.g. for an ILA)
);
  // Normal non-cacheable bufferable, unprivileged non-secure data.
  assign m_axi_awcache     = 4'b0011;
  assign m_axi_awprot      = 3'b000;
  assign m_axi_lad_arcache = 4'b0011;
  assign m_axi_lad_arprot  = 3'b000;
  assign m_axi_lad_awcache = 4'b0011;
  assign m_axi_lad_awprot  = 3'b000;

  omdc_card_core #(.RX_SYNC(RX_SYNC != 0)) u_core (
    .clk(clk), .arst(arst),
    .a_clk(rx_a_clk), .a_valid(rx_a_tvalid), .a_data(rx_a_tdata), .a_keep(rx_a_tkeep), .a_last(rx_a_tlast),
    .a_err(rx_a_tuser), .a_ovf(rx_a_ovf),
    .b_clk(rx_b_clk), .b_valid(rx_b_tvalid), .b_data(rx_b_tdata), .b_keep(rx_b_tkeep), .b_last(rx_b_tlast),
    .b_err(rx_b_tuser), .b_ovf(rx_b_ovf),
    .s_awvalid(s_axi_awvalid), .s_awready(s_axi_awready), .s_awaddr(s_axi_awaddr),
    .s_wvalid(s_axi_wvalid), .s_wready(s_axi_wready), .s_wdata(s_axi_wdata),
    .s_bvalid(s_axi_bvalid), .s_bready(s_axi_bready), .s_bresp(s_axi_bresp),
    .s_arvalid(s_axi_arvalid), .s_arready(s_axi_arready), .s_araddr(s_axi_araddr),
    .s_rvalid(s_axi_rvalid), .s_rready(s_axi_rready), .s_rdata(s_axi_rdata), .s_rresp(s_axi_rresp),
    .m_awvalid(m_axi_awvalid), .m_awready(m_axi_awready), .m_awaddr(m_axi_awaddr), .m_awlen(m_axi_awlen),
    .m_awsize(m_axi_awsize), .m_awburst(m_axi_awburst),
    .m_wvalid(m_axi_wvalid), .m_wready(m_axi_wready), .m_wdata(m_axi_wdata), .m_wstrb(m_axi_wstrb),
    .m_wlast(m_axi_wlast),
    .m_bvalid(m_axi_bvalid), .m_bready(m_axi_bready), .m_bresp(m_axi_bresp),
    .m_lad_araddr(m_axi_lad_araddr), .m_lad_arlen(m_axi_lad_arlen), .m_lad_arsize(m_axi_lad_arsize),
    .m_lad_arburst(m_axi_lad_arburst), .m_lad_arvalid(m_axi_lad_arvalid), .m_lad_arready(m_axi_lad_arready),
    .m_lad_rdata(m_axi_lad_rdata), .m_lad_rresp(m_axi_lad_rresp), .m_lad_rlast(m_axi_lad_rlast),
    .m_lad_rvalid(m_axi_lad_rvalid), .m_lad_rready(m_axi_lad_rready),
    .m_lad_awaddr(m_axi_lad_awaddr), .m_lad_awlen(m_axi_lad_awlen), .m_lad_awsize(m_axi_lad_awsize),
    .m_lad_awburst(m_axi_lad_awburst), .m_lad_awvalid(m_axi_lad_awvalid), .m_lad_awready(m_axi_lad_awready),
    .m_lad_wdata(m_axi_lad_wdata), .m_lad_wstrb(m_axi_lad_wstrb), .m_lad_wlast(m_axi_lad_wlast),
    .m_lad_wvalid(m_axi_lad_wvalid), .m_lad_wready(m_axi_lad_wready),
    .m_lad_bresp(m_axi_lad_bresp), .m_lad_bvalid(m_axi_lad_bvalid), .m_lad_bready(m_axi_lad_bready),
    .now_ns(now_ns)
  );
endmodule
/* verilator lint_on UNUSEDSIGNAL */
