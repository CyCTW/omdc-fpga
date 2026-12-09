// Plain-Verilog wrapper of xgmii64_rx (hw/rtl/xgmii_gear.sv: xgmii_gear then
// xgmii_rx) for a Vivado block design: one port's receive path when the
// 10G/25G Ethernet Subsystem is configured as BASE-R PCS/PMA only (included
// with Vivado; its MAC is a separately licensed feature) and its receive
// interface is the 64-bit XGMII bus PG210 documents (rx_mii_d[63:0],
// rx_mii_c[7:0] on rx_mii_clk, 156.25 MHz for 10G, a word every cycle).
//   mii_clk / mii_d / mii_c  that XGMII bus and its clock (the shell drives
//                 the subsystem's rx_mii_clk input, e.g. with tx_mii_clk);
//   clk           the core clock (at least twice mii_clk; e.g. 2 x tx_mii_clk
//                 from one MMCM, or 322.27 MHz);
//   arst          asynchronous, active high (synchronized here to both clocks);
//   m             AXI4-Stream (no TREADY) in clk to omdc_card_core_bd's rx_a /
//                 rx_b, whose RX_SYNC = 1 (no second clock crossing);
//                 TUSER = frame error on the last beat;
//   mii_ovf       (mii_clk) pulses for an XGMII word discarded (core clock too
//                 slow; never expected); err_cnt / drop_cnt (clk): frames ended
//                 with an error / discarded. For an ILA.
// Checked here only by lint (ctest xgmii64_rx_bd_lint); the interface
// attributes are untested in Vivado.
module xgmii64_rx_bd (
  (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 mii_clk CLK" *)
  input  wire         mii_clk,
  input  wire [63:0]  mii_d,
  input  wire [7:0]   mii_c,
  output wire         mii_ovf,
  (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
  (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF m, ASSOCIATED_RESET arst" *)
  input  wire         clk,
  (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 arst RST" *)
  (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_HIGH" *)
  input  wire         arst,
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
  // reset synchronizers (assert asynchronously, release after two edges)
  (* ASYNC_REG = "TRUE" *) reg [1:0] rs_w = 2'b11;
  (* ASYNC_REG = "TRUE" *) reg [1:0] rs_r = 2'b11;
  always @(posedge mii_clk or posedge arst)
    if (arst) rs_w <= 2'b11;
    else      rs_w <= {rs_w[0], 1'b0};
  always @(posedge clk or posedge arst)
    if (arst) rs_r <= 2'b11;
    else      rs_r <= {rs_r[0], 1'b0};

  xgmii64_rx u_rx (
    .mii_clk(mii_clk), .mii_rst(rs_w[1]), .mii_d(mii_d), .mii_c(mii_c), .mii_ovf(mii_ovf),
    .clk(clk), .rst(rs_r[1]),
    .m_valid(m_tvalid), .m_data(m_tdata), .m_keep(m_tkeep), .m_last(m_tlast), .m_err(m_tuser),
    .err_cnt(err_cnt), .drop_cnt(drop_cnt));
endmodule
