// Per-port packet data FIFO between the UDP parser and the arbiter.
//
// * Admission per frame: a frame is written only if all of its words fit
//   (checked on its first word, whose meta carries the length). Overflow thus
//   loses whole packets, which the other line or a declared gap covers; a
//   partial packet would leave the arbiter waiting for words that never come.
// * The four oldest words are visible at once and up to four can be popped per
//   cycle (the arbiter reads a packet header in two cycles). They come from an
//   eight-word register buffer (`ob`, the words rp+rq .. rp+rq+oc-1), refilled from
//   memory with up to four words a cycle. The arbiter's pop count thus only
//   shifts the buffer: the memory read, its bank rotation and the placement of
//   the new words depend on registers alone (reading the memory directly put
//   the read pointer -> memory -> arbiter -> pop count -> read pointer loop in
//   one cycle: 10 LUT levels). A word written at cycle t is visible at t+2.
//   The memory is four banks interleaved by word address, each with one write
//   and one asynchronous read port (distributed RAM: DEPTH = 2048 is 4 x 512 x
//   34 bits, about 1,600 LUTs); bank b serves whichever of the four words read
//   falls into it. (A single array with four read ports would be replicated
//   per port by synthesis: ~35,000 LUTs.)
// * The end of every frame written is queued. Once the head frame has been
//   written completely, `drop` discards the rest of it in one cycle: a
//   duplicate packet (normally the slower line's copy) costs the arbiter its
//   header read only (the buffer is emptied and refilled from the frame end
//   on: the words behind it are still in memory). Popping a frame's last word
//   dequeues its end as well.

module pkt_fifo #(
  parameter int DEPTH = 1024,  // words, power of two
  parameter int MW = 85        // meta width
) (
  input  logic          clk,
  input  logic          rst,
  // from the parser
  input  logic          in_valid,
  input  logic          in_sop,
  input  logic [13:0]   in_words,  // with in_sop: words in this frame
  input  logic [MW-1:0] in_meta,   // with in_sop
  input  logic [33:0]   in_word,   // {err, last, data}
  // to the arbiter
  output logic          meta_empty,
  output logic [MW-1:0] meta_head,
  input  logic          meta_pop,
  output logic [3:0]    avail,     // thermometer: avail[k] = more than k words in the buffer (k < 4)
  output logic [4*34-1:0] heads,   // word k at [34k +: 34]
  input  logic [2:0]    pop_n,
  output logic          frame_end, // the head frame has been written completely (as of last cycle: see below)
  input  logic          drop,      // with frame_end: discard the rest of the head frame
  output logic [31:0]   dropped_frames
);
  localparam int AW = $clog2(DEPTH);
  localparam int BW = AW - 2;  // bank address bits
  localparam int MD = 16;  // meta entries
  (* ram_style = "distributed" *) logic [33:0] bank0 [DEPTH / 4];
  (* ram_style = "distributed" *) logic [33:0] bank1 [DEPTH / 4];
  (* ram_style = "distributed" *) logic [33:0] bank2 [DEPTH / 4];
  (* ram_style = "distributed" *) logic [33:0] bank3 [DEPTH / 4];
  logic [33:0]   brd [4];
  logic [AW:0]   wp, rp;         // rp: read pointer as of last cycle's pop (rp + rq is the current one)
  logic [2:0]    rq;             // last cycle's pop count, not yet in rp
  logic [AW:0]   rpm;            // memory read pointer: rp + rq + oc
  logic [3:0]    oc;             // words in the buffer
  logic [AW:0]   mcnt;           // words in memory behind the buffer, but last cycle's write
  logic          wq;             // last cycle's write: wp - rpm = mcnt + wq
  logic [7:0][33:0] ob;          // the words rp + rq .. rp + rq + oc - 1 (packed: registers, not a memory)
  logic [3:0][BW-1:0] bra;       // bank read addresses for rpm (registered)
  logic [MW-1:0] mmem [MD];
  logic [4:0]    mwp, mrp;
  logic          admit;  // current frame is being written
  // Frame ends (pointer after the last word). Frames with data in the FIFO:
  // at most MD unpicked plus the one being read, so 32 entries never fill.
  localparam int FD = 32;
  logic [AW:0]   fmem [FD];
  logic [5:0]    fwp, frp;
  // A frame end popped is counted into frp a cycle later (fq): the pop count
  // goes to a register, not through the last-word select into frp's adder.
  // Nothing reads frp that soon: the arbiter needs several cycles (POST,
  // IDLE, HDR, PRE, DECIDE) from a frame's last word to the next drop.
  logic          fq;
  logic          popped_last;

  wire [AW:0] used  = wp - rp;  // up to 4 words more than stored (rq): room is that much conservative
  wire [AW:0] room  = (AW+1)'(DEPTH) - used;
  wire        mfull = (mwp - mrp) == 5'(MD);
  wire        fits  = {2'b0, in_words} <= 16'(room) && !mfull;
  wire        wr    = in_valid && (in_sop ? fits : admit);

  assign meta_empty = mwp == mrp;
  assign meta_head  = mmem[mrp[3:0]];
  for (genvar k = 0; k < 4; k++) begin : g_head
    assign heads[34*k +: 34] = ob[k];
  end
  // frame_end is fwp != frp as of the end of last cycle, registered (the
  // compare sat in front of the arbiter's drop decision -> pop count). Its
  // reader only uses it while skipping a frame whose last word has not been
  // popped: a frame end popped or dropped last cycle ends that skip, and a
  // frame end written last cycle shows a cycle later (a drop waits a cycle).
  wire fend_now = fwp != frp;
  // Whether the words popped include a last one, for every pop count
  // (registers only): the pop count selects.
  logic [4:0]  last_in;     // last_in[p]: one of ob[0 .. p-1] is a last word
  always_comb begin
    logic any;
    any = 1'b0;
    for (int p = 0; p < 5; p++) begin
      last_in[p] = any;
      if (p < 4) any = any || ob[p < 4 ? p : 0][32];
    end
  end
  assign popped_last = pop_n > 3'd4 ? last_in[4] : last_in[pop_n];

  // ---------------------------------------------------------------- refill
  // Words rpm .. rpm+3 from the banks (bank b holds rpm + ((b - rpm) mod 4)).
  assign brd[0] = bank0[bra[0]];
  assign brd[1] = bank1[bra[1]];
  assign brd[2] = bank2[bra[2]];
  assign brd[3] = bank3[bra[3]];
  wire [2:0]  m4    = mcnt[AW:2] != '0 || (mcnt[1:0] == 2'd3 && wq) ? 3'd4 : 3'(mcnt) + 3'(wq);
  wire [3:0]  room8 = 4'd8 - oc;
  wire [3:0]  fill  = {1'b0, m4} < room8 ? {1'b0, m4} : room8;  // words moved in this cycle
  // The buffer with the new words placed behind the old ones (depends on
  // registers only), then shifted by the pop count.
  logic [11:0][33:0] ob_w;
  always_comb begin
    for (int i = 0; i < 12; i++) ob_w[i] = '0;
    for (int i = 0; i < 8; i++)
      if (4'(i) < oc) ob_w[i] = ob[i];
      else ob_w[i] = brd[2'(rpm[1:0] + 2'(i) - oc[1:0])];
  end
  wire [3:0] oc_n = oc + fill - 4'(pop_n);
  // avail[k] next = oc_n > k = (oc + fill) > k + pop_n: the compares of
  // oc + fill (registers only) are made ahead, the pop count only selects.
  wire [3:0] oc_f = oc + fill;
  logic [7:0] f_gt;
  always_comb for (int j = 0; j < 8; j++) f_gt[j] = oc_f > 4'(j);
  logic [3:0] av_n;
  always_comb
    for (int k = 0; k < 4; k++)
      case (pop_n)
        3'd0: av_n[k] = f_gt[k];
        3'd1: av_n[k] = f_gt[k + 1];
        3'd2: av_n[k] = f_gt[k + 2];
        3'd3: av_n[k] = f_gt[k + 3];
        default: av_n[k] = f_gt[k + 4];
      endcase
  // Next read pointer and its bank addresses. Bank b's word is rpm + d_b
  // (d_b = (b - rpm) mod 4); once consumed, the bank's next word is 4 on: its
  // address goes up by one. On a drop, from the frame end.
  wire [AW:0] fend_p = fmem[frp[4:0]];
  logic [AW:0] rpm_n;
  logic [3:0][BW-1:0] bra_n;
  always_comb begin
    if (drop && fend_now) begin
      rpm_n = fend_p;
      for (int b = 0; b < 4; b++) bra_n[b] = fend_p[AW-1:2] + BW'(2'(b) < fend_p[1:0]);
    end else begin
      rpm_n = rpm + (AW+1)'(fill);
      for (int b = 0; b < 4; b++) bra_n[b] = {1'b0, 2'(2'(b) - rpm[1:0])} < 3'(fill) ? bra[b] + 1'b1 : bra[b];
    end
  end

  always_ff @(posedge clk) begin
    if (wr) begin
      case (wp[1:0])
        2'd0: bank0[wp[AW-1:2]] <= in_word;
        2'd1: bank1[wp[AW-1:2]] <= in_word;
        2'd2: bank2[wp[AW-1:2]] <= in_word;
        default: bank3[wp[AW-1:2]] <= in_word;
      endcase
    end
  end

  always_ff @(posedge clk) begin
    if (rst) begin
      wp <= '0;
      rp <= '0;
      rq <= '0;
      rpm <= '0;
      oc <= '0;
      avail <= '0;
      mcnt <= '0;
      wq <= 1'b0;
      for (int b = 0; b < 4; b++) bra[b] <= '0;
      mwp <= '0;
      mrp <= '0;
      admit <= 1'b0;
      fwp <= '0;
      frp <= '0;
      fq <= 1'b0;
      frame_end <= 1'b0;
      dropped_frames <= '0;
    end else begin
      if (in_valid && in_sop) begin
        admit <= fits;
        if (fits) begin
          mmem[mwp[3:0]] <= in_meta;
          mwp <= mwp + 5'd1;
        end else begin
          dropped_frames <= dropped_frames + 32'd1;
        end
      end
      if (wr) begin
        wp <= wp + 1'b1;
        if (in_word[32]) begin
          fmem[fwp[4:0]] <= wp + 1'b1;
          fwp <= fwp + 6'd1;
        end
      end
      if (meta_pop && !meta_empty) mrp <= mrp + 5'd1;
      rpm <= rpm_n;
      wq <= wr;  // `wr` comes late (the room check): counted next cycle
      bra <= bra_n;
      frame_end <= fend_now;
      if (drop && fend_now) begin
        rp <= fend_p;
        rq <= '0;
        frp <= frp + 6'd1;
        fq <= 1'b0;
        oc <= '0;
        avail <= '0;
        mcnt <= wp - fend_p;
      end else begin
        rp <= rp + (AW+1)'(rq);  // the pop count goes to a register first, not into the adder
        rq <= pop_n;
        oc <= oc_n;
        avail <= av_n;  // registered
        mcnt <= mcnt + (AW+1)'(wq) - (AW+1)'(fill);
        frp <= frp + 6'(fq);
        fq <= popped_last;
      end
    end
  end

  always_ff @(posedge clk)
    for (int i = 0; i < 8; i++)
      case (pop_n)
        3'd0: ob[i] <= ob_w[i];
        3'd1: ob[i] <= ob_w[i + 1];
        3'd2: ob[i] <= ob_w[i + 2];
        3'd3: ob[i] <= ob_w[i + 3];
        default: ob[i] <= ob_w[i + 4];
      endcase
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && fq && (drop || $past(drop))) $error("pkt_fifo: a drop within a cycle of a frame's last word");
  always_ff @(posedge clk)
    if (!rst && rpm != rp + (AW+1)'(rq) + (AW+1)'(oc)) $error("pkt_fifo: rp + rq + oc != rpm");
  always_ff @(posedge clk)
    if (!rst && drop && !fend_now) $error("pkt_fifo: drop without a complete frame");
`endif
`ifdef FORMAL
  // hw/formal/pkt_fifo.ys (bounded check, Yosys' built-in SAT). Assumed: the
  // arbiter's contract (pops only words it has, never past a last word, drops
  // only a complete head frame, without a pop and not with a frame end still
  // pending) and well-formed frames from the parser (hw/formal/pkt_fifo_formal.sv).
  function automatic logic [33:0] word_at(input logic [AW:0] a);
    case (a[1:0])
      2'd0: word_at = bank0[a[AW-1:2]];
      2'd1: word_at = bank1[a[AW-1:2]];
      2'd2: word_at = bank2[a[AW-1:2]];
      default: word_at = bank3[a[AW-1:2]];
    endcase
  endfunction
  wire [AW:0] f_rcur = rp + (AW+1)'(rq);   // the current read pointer
  wire [AW:0] f_fend = fmem[frp[4:0]];
  always_comb begin
    if (!rst) begin
      assume (pop_n <= 3'd4 && (pop_n == 3'd0 || avail[pop_n - 3'd1]));
      for (int k = 0; k < 3; k++) if (3'(k + 1) < pop_n) assume (!ob[k][32]);
      if (drop) assume (fend_now && pop_n == 3'd0 && !fq);
    end
  end
  always_comb begin
    if (!rst) begin
      assert (rpm == f_rcur + (AW+1)'(oc));                    // the buffer holds rcur .. rpm-1
      assert (oc <= 4'd8);
      for (int k = 0; k < 4; k++) assert (avail[k] == (oc > 4'(k)));
      assert (wp - rpm == mcnt + (AW+1)'(wq));                 // the rest is in memory
      assert (wp - f_rcur <= (AW+1)'(DEPTH));                  // no unread word overwritten
      for (int i = 0; i < 8; i++)                              // the buffer is the memory's words
        if (4'(i) < oc) assert (ob[i] == word_at(f_rcur + (AW+1)'(i)));
      for (int b = 0; b < 4; b++)                              // bank b reads word rpm + ((b - rpm) mod 4)
        assert (bra[b] == BW'((rpm + (AW+1)'(2'(2'(b) - rpm[1:0]))) >> 2));
      assert (fwp - frp <= 6'(FD));
      if (fend_now && !fq)                                     // the head frame ends after rcur, by wp
        assert (f_fend - f_rcur >= (AW+1)'(1) && f_fend - f_rcur <= wp - f_rcur);
    end
  end
`endif
`ifdef VERILATOR
  always_ff @(posedge clk)
    for (int k = 0; k < 4; k++)
      if (!rst && avail[k] != (oc > 4'(k))) $error("pkt_fifo: avail differs from the buffer count");
`endif
endmodule
