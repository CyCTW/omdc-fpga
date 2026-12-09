// Formal harness for xgmii_gear (hw/formal/xgmii_gear.ys), the same as
// rx_cdc's (hw/formal/rx_cdc_formal.sv): the two clocks and the inputs are
// free signals of the global (solver) clock, so every phase and frequency
// relation is covered. The resets are asserted together (one rises only while
// or when the other is high; either rising starts the hold of both, as with one
// source through two reset synchronizers), each held for at least 3 edges of
// each clock, released in any order.
module xgmii_gear_formal (
  input wire        wclk,
  input wire        rclk,
  input wire        wrst,
  input wire        rrst,
  input wire [63:0] w_d,
  input wire [7:0]  w_c
);
  wire        w_ovf, o_en;
  wire [31:0] o_d;
  wire [3:0]  o_c;
  xgmii_gear #(.AW(2)) dut (
    .wclk, .wrst, .w_d, .w_c, .w_ovf, .rclk, .rrst, .o_en, .o_d, .o_c
  );

  reg pwclk = 1'b0, prclk = 1'b0, pwrst = 1'b0, prrst = 1'b0;
  // edges of each clock that sampled each reset high (saturating at 3)
  reg [1:0] ww = 2'd0, wr = 2'd0, rw = 2'd0, rr = 2'd0;
  wire wedge = wclk && !pwclk;
  wire redge = rclk && !prclk;
  wire rise  = (wrst && !pwrst) || (rrst && !prrst);
  always @($global_clock) begin
    pwclk <= wclk;
    prclk <= rclk;
    pwrst <= wrst;
    prrst <= rrst;
    // a reset rising starts a new episode for both (one source, rst_sync)
    if (!wrst || rise) {ww, wr} <= 4'd0;
    else begin
      if (wedge && pwrst && ww != 2'd3) ww <= ww + 2'd1;
      if (redge && pwrst && wr != 2'd3) wr <= wr + 2'd1;
    end
    if (!rrst || rise) {rw, rr} <= 4'd0;
    else begin
      if (wedge && prrst && rw != 2'd3) rw <= rw + 2'd1;
      if (redge && prrst && rr != 2'd3) rr <= rr + 2'd1;
    end
  end
  always @* begin
    if (wrst && !pwrst) assume (rrst);
    if (rrst && !prrst) assume (wrst);
    if (pwrst && !wrst) assume (ww == 2'd3 && wr == 2'd3);
    if (prrst && !rrst) assume (rw == 2'd3 && rr == 2'd3);
  end
endmodule
