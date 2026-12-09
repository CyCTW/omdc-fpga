// 64-bit XGMII (PCS/PMA-only Ethernet subsystem, rx_mii_d / rx_mii_c on
// rx_mii_clk, 156.25 MHz for 10G) → 32-bit XGMII-style half-words in the core
// clock, for xgmii_rx.
//
// PG210 documents the subsystem's PCS-only receive interface as a 64-bit
// XGMII bus (8 lanes, rx_mii_c[k] = lane k is a control character) on
// rx_mii_clk, an input, with the receive clock-compensation FIFO inside the
// PCS: the bus carries a word every rx_mii_clk cycle (idles included) and
// has no valid signal. /S/ is in lane 0 or lane 4.
//
// Every word goes through a small asynchronous FIFO (Gray pointers through two
// ASYNC_REG flip-flops, distributed RAM) into the core clock and leaves as two
// half-words, lanes 0–3 then lanes 4–7 (en = 1 for each; en = 0 when the FIFO
// is empty). An /S/ in lane 4 thus starts a half-word, as xgmii_rx requires.
// The reader takes one word per two core clock cycles, so it keeps up when
// the core clock is at least twice rx_mii_clk: exactly twice when both come
// from one source (core clock = 2 × tx_mii_clk, rx_mii_clk = tx_mii_clk), or
// faster (322.27 MHz: 3% margin). If the FIFO is ever full (a core clock too
// slow) the incoming word is discarded and w_ovf pulses (write clock); the
// frame it belonged to then fails xgmii_rx's FCS or control check.
//
// Resets: wrst / rrst synchronous to their clock (rst_sync), asserted
// together, released in any order. Latency (tb_xgmii64_rx): with xgmii_rx,
// 4–6 core clock cycles from the MII clock edge that writes a frame's first
// byte to that byte's beat out of xgmii_rx (one more when it is in lane 4).

module xgmii_gear #(
  parameter int AW = 3                 // 2^AW words
) (
  input  logic        wclk,            // rx_mii_clk
  input  logic        wrst,
  input  logic [63:0] w_d,
  input  logic [7:0]  w_c,
  output logic        w_ovf,
  input  logic        rclk,            // core clock
  input  logic        rrst,
  output logic        o_en,
  output logic [31:0] o_d,
  output logic [3:0]  o_c
);
  localparam int N = 1 << AW;

  (* ram_style = "distributed" *) logic [71:0] mem [N];

  logic [AW:0] wbin, wgray, rbin, rgray;
  (* ASYNC_REG = "TRUE" *) logic [AW:0] rg_s1, rg_s2;   // rgray in the write clock
  (* ASYNC_REG = "TRUE" *) logic [AW:0] wg_s1, wg_s2;   // wgray in the read clock

  // ---- write clock ----------------------------------------------------------
  wire        full   = wgray == {~rg_s2[AW:AW-1], rg_s2[AW-2:0]};
  wire [AW:0] wbin_n = wbin + {{AW{1'b0}}, !full};

  always_ff @(posedge wclk) begin
    if (!full) mem[wbin[AW-1:0]] <= {w_c, w_d};
  end

  always_ff @(posedge wclk) begin
    rg_s1 <= rgray;
    rg_s2 <= rg_s1;
    if (wrst) begin
      rg_s1 <= '0;
      rg_s2 <= '0;
      wbin  <= '0;
      wgray <= '0;
      w_ovf <= 1'b0;
    end else begin
      wbin  <= wbin_n;
      wgray <= wbin_n ^ (wbin_n >> 1);
      w_ovf <= full;
    end
  end

  // ---- read clock -----------------------------------------------------------
  wire        empty = rgray == wg_s2;
  logic [71:0] word;   // {c, d} of the word being sent
  logic        have;   // word holds a word not yet fully sent
  logic        half;   // its next half-word is lanes 4–7
  wire         take   = !empty && (!have || half);
  wire [AW:0]  rbin_n = rbin + {{AW{1'b0}}, take};

  always_ff @(posedge rclk) begin
    wg_s1 <= wgray;
    wg_s2 <= wg_s1;
    o_en  <= have;
    o_d   <= half ? word[63:32] : word[31:0];
    o_c   <= half ? word[71:68] : word[67:64];
    if (have) begin
      half <= 1'b1;
      if (half) have <= 1'b0;
    end
    if (take) begin
      word <= mem[rbin[AW-1:0]];
      have <= 1'b1;
      half <= 1'b0;
    end
    rbin  <= rbin_n;
    rgray <= rbin_n ^ (rbin_n >> 1);
    if (rrst) begin
      wg_s1 <= '0;
      wg_s2 <= '0;
      rbin  <= '0;
      rgray <= '0;
      have  <= 1'b0;
      half  <= 1'b0;
      o_en  <= 1'b0;
    end
  end

`ifdef FORMAL
  // hw/formal/xgmii_gear.ys: for any phase and frequency of the two clocks,
  // the writer never overwrites a word not yet read and the reader never
  // reads past the writer (occupancy 0 .. N); the pointers cross as Gray code.
  wire [AW:0] occ = wbin - rbin;
  always @* begin
    if (!wrst && !rrst) assert (occ <= N[AW:0]);
    assert (wgray == (wbin ^ (wbin >> 1)));
    assert (rgray == (rbin ^ (rbin >> 1)));
  end
`endif
endmodule

/* verilator lint_off DECLFILENAME */
// The PCS-only receive path of one port in the core clock: xgmii_gear then
// xgmii_rx (hw/rtl/xgmii_rx.sv). The output is the core's MAC stream in the
// core clock (omdc_card_core's a_clk / b_clk = the core clock).
module xgmii64_rx (
  input  logic        mii_clk,
  input  logic        mii_rst,          // synchronous to mii_clk
  input  logic [63:0] mii_d,
  input  logic [7:0]  mii_c,
  output logic        mii_ovf,
  input  logic        clk,
  input  logic        rst,              // synchronous to clk
  output logic        m_valid,
  output logic [31:0] m_data,
  output logic [3:0]  m_keep,
  output logic        m_last,
  output logic        m_err,
  output logic [31:0] err_cnt,
  output logic [31:0] drop_cnt
);
  logic        en;
  logic [31:0] d;
  logic [3:0]  c;
  xgmii_gear u_gear (
    .wclk(mii_clk), .wrst(mii_rst), .w_d(mii_d), .w_c(mii_c), .w_ovf(mii_ovf),
    .rclk(clk), .rrst(rst), .o_en(en), .o_d(d), .o_c(c));
  xgmii_rx u_rx (
    .clk, .rst, .en, .d, .c, .m_valid, .m_data, .m_keep, .m_last, .m_err, .err_cnt, .drop_cnt);
endmodule
/* verilator lint_on DECLFILENAME */
