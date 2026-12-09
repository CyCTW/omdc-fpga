// The OMD-C core with its receive clock crossings, as the board shell
// instantiates it:
//
//   MAC A (a_clk) ─► rx_cdc ─┐
//                            ├─► omdc_system (clk) ─► AXI4 to the PCIe bridge / HBM
//   MAC B (b_clk) ─► rx_cdc ─┘   AXI4-Lite from the PCIe BAR
//
// clk is a free-running 322.265625 MHz clock (the transceivers' TX user clock
// or a clock from the same reference): not a recovered receive clock, which
// stops when its link drops. Each receive stream crosses into it through
// rx_cdc (3–4 core cycles, see rx_cdc.sv); a frame's receive time stamp is
// taken when its first beat leaves the crossing, so it now includes those
// cycles and up to one cycle of phase jitter between the two clocks (a
// constant part of that is the same for both lines).
//
// arst is the shell's asynchronous reset (PCIe user reset, or a MAC not yet
// locked); it is synchronized into each of the three clock domains here
// (rst_sync), so all of them are asserted together and released within a few
// cycles of each other, as rx_cdc requires.
//
// a_ovf / b_ovf (in a_clk / b_clk) pulse for every receive beat a crossing had
// to discard because the core fell behind (it should never happen with the
// clocks within ±100 ppm each). A frame cut that way reaches the core with
// err set and is counted with the MAC errors; a frame lost whole is not
// counted in the core: wire these to an ILA or a counter in the shell.
//
// Timing constraints for the crossings: hw/syn/omdc_card_ooc.xdc.
//
// RX_SYNC = 1 (the PCS/PMA-only shell): the receive streams come from
// xgmii_rx already in clk; they pass one register instead of rx_cdc.

module omdc_card_core #(
  parameter int CH_W   = 4,
  parameter int NCH    = 4,
  parameter int MAXH   = 7,
  parameter int NTAB   = 8,
  parameter int FIFO_WORDS = 2048,
  parameter int EVQ_AW = 12,
  parameter int NREC   = 4,
  parameter int REC_AW = 12,
  parameter int SLOT_W = 5,
  parameter int TB     = 15,
  parameter int BB_MAX = 12,
  parameter int NSTASH = 16,
  parameter int DMAX   = 10,
  parameter int LAD_NC = 16,    // price ladder word cache entries
  parameter int LAD_MAXW = 8,   // price ladder writes outstanding
  parameter int SQ_AW  = 4,     // snapshot record FIFO
  parameter int DW     = 512,   // AXI4 write data width
  parameter int MAX_OUT = 16,
  parameter int CDC_AW = 4,     // receive crossing FIFO: 2^CDC_AW beats
  // 1: the receive streams are already in clk (the PCS/PMA-only shell, where
  // xgmii_gear crosses the 64-bit XGMII words into the core clock): no
  // rx_cdc, a_clk / b_clk unused, a_ovf / b_ovf 0
  parameter bit RX_SYNC = 1'b0
) (
  input  logic              clk,
  input  logic              arst,
  // MAC A receive stream (a_clk)
  input  logic              a_clk,
  input  logic              a_valid,
  input  logic [31:0]       a_data,
  input  logic [3:0]        a_keep,
  input  logic              a_last,
  input  logic              a_err,
  output logic              a_ovf,
  // MAC B receive stream (b_clk)
  input  logic              b_clk,
  input  logic              b_valid,
  input  logic [31:0]       b_data,
  input  logic [3:0]        b_keep,
  input  logic              b_last,
  input  logic              b_err,
  output logic              b_ovf,
  // everything below on clk
  // AXI4-Lite control
  input  logic              s_awvalid,
  output logic              s_awready,
  input  logic [11:0]       s_awaddr,
  input  logic              s_wvalid,
  output logic              s_wready,
  input  logic [31:0]       s_wdata,
  output logic              s_bvalid,
  input  logic              s_bready,
  output logic [1:0]        s_bresp,
  input  logic              s_arvalid,
  output logic              s_arready,
  input  logic [11:0]       s_araddr,
  output logic              s_rvalid,
  input  logic              s_rready,
  output logic [31:0]       s_rdata,
  output logic [1:0]        s_rresp,
  // AXI4 write master (snapshot records)
  output logic              m_awvalid,
  input  logic              m_awready,
  output logic [63:0]       m_awaddr,
  output logic [7:0]        m_awlen,
  output logic [2:0]        m_awsize,
  output logic [1:0]        m_awburst,
  output logic              m_wvalid,
  input  logic              m_wready,
  output logic [DW-1:0]     m_wdata,
  output logic [DW/8-1:0]   m_wstrb,
  output logic              m_wlast,
  input  logic              m_bvalid,
  output logic              m_bready,
  input  logic [1:0]        m_bresp,
  // AXI4 master, 64-bit (price ladder: HBM / DDR)
  output logic [63:0]       m_lad_araddr,
  output logic [7:0]        m_lad_arlen,
  output logic [2:0]        m_lad_arsize,
  output logic [1:0]        m_lad_arburst,
  output logic              m_lad_arvalid,
  input  logic              m_lad_arready,
  input  logic [63:0]       m_lad_rdata,
  input  logic [1:0]        m_lad_rresp,
  input  logic              m_lad_rlast,
  input  logic              m_lad_rvalid,
  output logic              m_lad_rready,
  output logic [63:0]       m_lad_awaddr,
  output logic [7:0]        m_lad_awlen,
  output logic [2:0]        m_lad_awsize,
  output logic [1:0]        m_lad_awburst,
  output logic              m_lad_awvalid,
  input  logic              m_lad_awready,
  output logic [63:0]       m_lad_wdata,
  output logic [7:0]        m_lad_wstrb,
  output logic              m_lad_wlast,
  output logic              m_lad_wvalid,
  input  logic              m_lad_wready,
  input  logic [1:0]        m_lad_bresp,
  input  logic              m_lad_bvalid,
  output logic              m_lad_bready,
  output logic [63:0]       now_ns
);
  logic rst, a_rst, b_rst;
  rst_sync u_rst   (.clk(clk),   .arst, .rst(rst));
  rst_sync u_rst_a (.clk(a_clk), .arst, .rst(a_rst));
  rst_sync u_rst_b (.clk(b_clk), .arst, .rst(b_rst));

  logic        ca_valid, ca_last, ca_err, cb_valid, cb_last, cb_err;
  logic [31:0] ca_data, cb_data;
  logic [3:0]  ca_keep, cb_keep;

  if (RX_SYNC) begin : g_sync
    // one register stage (the shell's receive path ends in a register too)
    always_ff @(posedge clk) begin
      {ca_valid, ca_data, ca_keep, ca_last, ca_err} <= {a_valid, a_data, a_keep, a_last, a_err};
      {cb_valid, cb_data, cb_keep, cb_last, cb_err} <= {b_valid, b_data, b_keep, b_last, b_err};
      if (rst) begin
        ca_valid <= 1'b0;
        cb_valid <= 1'b0;
      end
    end
    assign a_ovf = 1'b0;
    assign b_ovf = 1'b0;
    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_rx_clk = &{1'b0, a_clk, b_clk, a_rst, b_rst};
    /* verilator lint_on UNUSEDSIGNAL */
  end else begin : g_cdc
    rx_cdc #(.AW(CDC_AW)) u_cdc_a (
      .wclk(a_clk), .wrst(a_rst), .w_valid(a_valid), .w_data(a_data), .w_keep(a_keep),
      .w_last(a_last), .w_err(a_err), .w_ovf(a_ovf),
      .rclk(clk), .rrst(rst), .r_valid(ca_valid), .r_data(ca_data), .r_keep(ca_keep),
      .r_last(ca_last), .r_err(ca_err));
    rx_cdc #(.AW(CDC_AW)) u_cdc_b (
      .wclk(b_clk), .wrst(b_rst), .w_valid(b_valid), .w_data(b_data), .w_keep(b_keep),
      .w_last(b_last), .w_err(b_err), .w_ovf(b_ovf),
      .rclk(clk), .rrst(rst), .r_valid(cb_valid), .r_data(cb_data), .r_keep(cb_keep),
      .r_last(cb_last), .r_err(cb_err));
  end

  omdc_system #(
    .CH_W(CH_W),
    .NCH(NCH),
    .MAXH(MAXH),
    .NTAB(NTAB),
    .FIFO_WORDS(FIFO_WORDS),
    .EVQ_AW(EVQ_AW),
    .NREC(NREC),
    .REC_AW(REC_AW),
    .SLOT_W(SLOT_W),
    .TB(TB),
    .BB_MAX(BB_MAX),
    .NSTASH(NSTASH),
    .DMAX(DMAX),
    .LAD_NC(LAD_NC),
    .LAD_MAXW(LAD_MAXW),
    .SQ_AW(SQ_AW),
    .DW(DW),
    .MAX_OUT(MAX_OUT)
  ) u_sys (
    .*,
    .a_valid(ca_valid), .a_data(ca_data), .a_keep(ca_keep), .a_last(ca_last), .a_err(ca_err),
    .b_valid(cb_valid), .b_data(cb_data), .b_keep(cb_keep), .b_last(cb_last), .b_err(cb_err)
  );
endmodule
