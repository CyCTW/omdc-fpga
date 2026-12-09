// Plain-Verilog wrapper of xgmii_rx (hw/rtl/xgmii_rx.sv) for a Vivado block
// design: the receive MAC between a 10G/25G Ethernet Subsystem configured as
// BASE-R PCS/PMA only (included with Vivado; its MAC is a separately licensed
// feature) and omdc_card_core_bd's rx_a / rx_b.
//   clk           the PCS's RX clock (rx_clk_out of that core; the same clock
//                 goes to omdc_card_core_bd's rx_*_clk);
//   arst          asynchronous, active high (synchronized here to clk);
//   pcs_en / pcs_d / pcs_c  the PCS's 32-bit receive interface: word valid,
//                 data (lane 0 = bits 7:0, first on the wire), control flags;
//   m             AXI4-Stream (no TREADY) to omdc_card_core_bd's rx_a / rx_b,
//                 TUSER = frame error on the last beat;
//   err_cnt / drop_cnt  frames ended with an error / discarded (ILA).
// Checked here only by lint (ctest xgmii_rx_bd_lint); the interface attributes
// are untested in Vivado.
module xgmii_rx_bd (
  (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
  (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF m, ASSOCIATED_RESET arst, FREQ_HZ 322265625" *)
  input  wire         clk,
  (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 arst RST" *)
  (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_HIGH" *)
  input  wire         arst,
  input  wire         pcs_en,
  input  wire [31:0]  pcs_d,
  input  wire [3:0]   pcs_c,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TVALID" *)
  output wire         m_tvalid,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TDATA" *)
  output wire [31:0]  m_tdata,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TKEEP" *)
  output wire [3:0]   m_tkeep,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TLAST" *)
  output wire         m_tlast,
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TUSER" *)
  output wire         m_tuser,
  output wire [31:0]  err_cnt,
  output wire [31:0]  drop_cnt
);
  (* ASYNC_REG = "TRUE" *) reg [1:0] rs = 2'b11;
  always @(posedge clk or posedge arst)
    if (arst) rs <= 2'b11;
    else      rs <= {rs[0], 1'b0};

  xgmii_rx u_mac (
    .clk(clk), .rst(rs[1]), .en(pcs_en), .d(pcs_d), .c(pcs_c),
    .m_valid(m_tvalid), .m_data(m_tdata), .m_keep(m_tkeep), .m_last(m_tlast), .m_err(m_tuser),
    .err_cnt(err_cnt), .drop_cnt(drop_cnt));
endmodule
