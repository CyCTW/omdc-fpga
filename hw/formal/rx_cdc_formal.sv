// Formal harness for rx_cdc (hw/formal/rx_cdc.ys): the two clocks and the
// inputs are free signals of the global (solver) clock, so every phase and
// frequency relation is covered. The resets follow rx_cdc's rule: asserted
// together (one rises only while or when the other is high; either rising
// starts the hold of both, as with one source through rst_sync), each held for at
// least 3 cycles of the slower clock (3 edges of each clock that sample it
// high), released in any order. (Held for 2 edges of its own clock only, the
// proof fails: a reader released before a slow writer's first reset edge
// takes the writer's stale pointer and reads a beat that was never written.)
module rx_cdc_formal (
  input wire        wclk,
  input wire        rclk,
  input wire        wrst,
  input wire        rrst,
  input wire        w_valid,
  input wire [31:0] w_data,
  input wire [3:0]  w_keep,
  input wire        w_last,
  input wire        w_err
);
  wire        w_ovf, r_valid, r_last, r_err;
  wire [31:0] r_data;
  wire [3:0]  r_keep;
  rx_cdc #(.AW(2)) dut (
    .wclk, .wrst, .w_valid, .w_data, .w_keep, .w_last, .w_err, .w_ovf,
    .rclk, .rrst, .r_valid, .r_data, .r_keep, .r_last, .r_err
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
