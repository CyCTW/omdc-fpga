// MAC receive stream → core clock: a small asynchronous FIFO for each port.
//
// Each 10GBASE-R port delivers its receive stream on its own recovered clock;
// the core (omdc_system) runs on one clock. All three are nominally
// 322.265625 MHz (±100 ppm each), and the receive stream is never valid every
// cycle (64b/66b overhead, preamble and inter-frame gap: about 3% of the cycles
// plus 5 per frame), so a reader that takes a beat every cycle it has one
// keeps up even when its clock is 200 ppm slow: the FIFO stays nearly empty.
//
// There is no backpressure (a MAC cannot wait). If the FIFO is ever full (a
// core clock far slower than the line, or a stuck reset) beats are dropped,
// but the core never sees a silently shortened frame:
//   - a frame whose first beat is dropped is dropped whole;
//   - a frame cut after some of its beats were written is closed with a
//     terminator beat (last = 1, err = 1, data and keep 0) written as soon as
//     there is room, so the frontend drops it as a MAC error (counted in the
//     frontend's error counter);
//   - the rest of the dropped frame is discarded up to its last beat, and so is
//     a following frame whose beats arrive while the terminator still waits.
// w_ovf pulses (write clock) for every discarded beat. After reset the writer
// also discards beats up to the first last beat: it may come out of reset in
// the middle of a frame (one frame lost at start, not counted in w_ovf).
//
// The pointers cross as Gray code through two flip-flops (ASYNC_REG); the
// memory is distributed RAM written on the write clock and read
// asynchronously in the read clock domain, its output registered there. A
// written beat is out of r_* 3–4 read clock cycles later. The shell's
// constraints must bound the Gray pointer paths (set_max_delay -datapath_only
// of one write / read clock period, see hw/syn/omdc_card_ooc.xdc) and the memory read
// path (the pointer is synchronized two cycles after the data was written).
//
// Resets: wrst and rrst are synchronous to their own clock (rst_sync below);
// assert both together (the shell derives them from one source; each must be
// held at least 3 cycles of the slower clock) and release them in any order.
// The synchronizers reset to 0, the other side's reset pointer.

module rx_cdc #(
  parameter int AW = 4               // 2^AW beats
) (
  input  logic        wclk,
  input  logic        wrst,
  input  logic        w_valid,
  input  logic [31:0] w_data,
  input  logic [3:0]  w_keep,
  input  logic        w_last,
  input  logic        w_err,
  output logic        w_ovf,
  input  logic        rclk,
  input  logic        rrst,
  output logic        r_valid,
  output logic [31:0] r_data,
  output logic [3:0]  r_keep,
  output logic        r_last,
  output logic        r_err
);
  localparam int N = 1 << AW;

  (* ram_style = "distributed" *) logic [37:0] mem [N];

  logic [AW:0] wbin, wgray;    // write clock
  logic [AW:0] rbin, rgray;    // read clock
  (* ASYNC_REG = "TRUE" *) logic [AW:0] rg_s1, rg_s2;   // rgray in the write clock
  (* ASYNC_REG = "TRUE" *) logic [AW:0] wg_s1, wg_s2;   // wgray in the read clock

  // ---- write clock ----------------------------------------------------------
  logic drop;     // discarding the input up to its last beat
  logic owe;      // the reader has an open frame: a terminator is owed
  logic open;     // the last beat written was not a last beat
  logic init;     // the discard after reset (not counted in w_ovf)

  wire full = wgray == {~rg_s2[AW:AW-1], rg_s2[AW-2:0]};

  logic        we;
  logic [37:0] wd;
  always_comb begin
    we = 1'b0;
    wd = {w_err, w_last, w_keep, w_data};
    if (owe && !full) begin
      we = 1'b1;
      wd = {1'b1, 1'b1, 4'd0, 32'd0};
    end else if (w_valid && !drop && !owe && !full) begin
      we = 1'b1;
    end
  end

  wire [AW:0] wbin_n = wbin + {{AW{1'b0}}, we};

  always_ff @(posedge wclk) begin
    if (we) mem[wbin[AW-1:0]] <= wd;
  end

  always_ff @(posedge wclk) begin
    rg_s1 <= rgray;
    rg_s2 <= rg_s1;
    if (wrst) begin
      rg_s1 <= '0;   // the read side is in reset too: its pointer is 0
      rg_s2 <= '0;
      wbin  <= '0;
      wgray <= '0;
      drop  <= 1'b1;
      owe   <= 1'b0;
      open  <= 1'b0;
      init  <= 1'b1;
      w_ovf <= 1'b0;
    end else begin
      wbin  <= wbin_n;
      wgray <= wbin_n ^ (wbin_n >> 1);
      w_ovf <= 1'b0;
      if (owe && !full) begin
        owe  <= 1'b0;
        open <= 1'b0;
        if (w_valid) begin
          drop  <= !w_last;
          w_ovf <= 1'b1;
        end
      end else if (w_valid) begin
        if (drop || owe || full) begin
          if (!drop && !owe) owe <= open;
          w_ovf <= !init;
          drop  <= !w_last;
          if (w_last) init <= 1'b0;
        end else begin
          open <= !w_last;
        end
      end
    end
  end

  // ---- read clock -----------------------------------------------------------

  wire empty = rgray == wg_s2;
  wire [AW:0] rbin_n = rbin + {{AW{1'b0}}, !empty};
  wire [37:0] rd = mem[rbin[AW-1:0]];

  always_ff @(posedge rclk) begin
    wg_s1 <= wgray;
    wg_s2 <= wg_s1;
    if (rrst) begin
      wg_s1   <= '0;
      wg_s2   <= '0;
      rbin    <= '0;
      rgray   <= '0;
      r_valid <= 1'b0;
    end else begin
      rbin    <= rbin_n;
      rgray   <= rbin_n ^ (rbin_n >> 1);
      r_valid <= !empty;
    end
    {r_err, r_last, r_keep, r_data} <= rd;
  end

`ifdef FORMAL
  // hw/formal/rx_cdc.ys: proved for any phase and frequency of the two clocks.
  // The writer never overwrites a beat not yet read, the reader never reads
  // past the writer (occupancy 0 .. N), and the pointers cross as Gray code.
  wire [AW:0] occ = wbin - rbin;
  always @* begin
    if (!wrst && !rrst) assert (occ <= N[AW:0]);
    assert (wgray == (wbin ^ (wbin >> 1)));
    assert (rgray == (rbin ^ (rbin >> 1)));
  end
`endif
endmodule

/* verilator lint_off DECLFILENAME */
// Reset synchronizer: asserts asynchronously, releases two clock edges after
// the source is released (the shell feeds it the PCIe user reset OR'ed with
// "MAC not locked"; one per clock domain).
module rst_sync (
  input  logic clk,
  input  logic arst,
  output logic rst
);
  (* ASYNC_REG = "TRUE" *) logic [1:0] s;
  always_ff @(posedge clk or posedge arst) begin
    if (arst) s <= 2'b11;
    else      s <= {s[0], 1'b0};
  end
  assign rst = s[1];
endmodule
/* verilator lint_on DECLFILENAME */
