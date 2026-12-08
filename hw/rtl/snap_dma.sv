// Snapshot records -> host ring (plan section 4.9). Record layout and ring
// rules: include/obl/hwmodel/snapshot_record.hpp.
//
// The book engine's snapshots go into a record FIFO of 2^SQ_AW entries.
// almost_full (registered, at 2^SQ_AW - 2 entries) goes to the engine's
// snap_hold, which stops it before its next snapshot, so with it connected
// nothing is lost: the events wait in the event FIFO instead. Without it (or
// if the producer ignores it), a snapshot arriving at a full FIFO is dropped
// and counted, and the next record that gets in carries the "dropped before"
// flag and the cumulative count.
//
// The writer takes a record when the ring has room (records started minus the
// host's consumer count < 2^cfg_ring_log2) and sends its L lines in order on
// a 64-byte write channel (wl_*: address, data, valid/ready; the PCIe DMA
// engine or an AXI master turns them into memory writes). Bytes 60..63 of
// every line carry the record index, so the host knows the record is complete
// when its last line shows the expected index. tx_ts is now_ns when the
// writer takes the record from the FIFO, the cycle before its first line.

module snap_dma #(
  parameter int SLOT_W = 5,
  parameter int CH_W   = 4,
  parameter int DMAX   = 10,
  parameter int SQ_AW  = 4      // record FIFO: 2^SQ_AW snapshots
) (
  input  logic                   clk,
  input  logic                   rst,
  // snapshots (book_engine snap_*)
  input  logic                   snap_valid,
  input  logic [SLOT_W-1:0]      snap_slot,
  input  logic                   snap_odd,
  input  logic [16:0]            snap_sec,
  input  logic [CH_W-1:0]        snap_ch,
  input  logic [31:0]            snap_seq,
  input  logic [3:0]             snap_op,
  input  logic                   snap_stale,
  input  logic [63:0]            snap_ts,
  input  logic [3:0]             snap_nb,
  input  logic [3:0]             snap_na,
  input  logic [DMAX*32-1:0]     snap_bid_price,
  input  logic [DMAX*44-1:0]     snap_bid_qty,
  input  logic [DMAX*20-1:0]     snap_bid_cnt,
  input  logic [DMAX*32-1:0]     snap_ask_price,
  input  logic [DMAX*44-1:0]     snap_ask_qty,
  input  logic [DMAX*20-1:0]     snap_ask_cnt,
  input  logic [63:0]            now_ns,
  // configuration (written while cfg_enable is 0)
  input  logic                   cfg_enable,     // 0: once the writer is idle, the FIFO, the ring
                                                 // position and the counters are reset
  input  logic [63:0]            cfg_base,       // 64-byte aligned
  input  logic [4:0]             cfg_ring_log2,  // records in the ring: 2^cfg_ring_log2 (1..24)
  input  logic [31:0]            host_consumed,  // records the host has taken (0 when enabling)
  // 64-byte line writes
  output logic                   wl_valid,
  input  logic                   wl_ready,
  output logic [63:0]            wl_addr,
  output logic [511:0]           wl_data,
  // status
  output logic [31:0]            rec_started,    // records taken from the FIFO (next record index)
  output logic [31:0]            rec_written,    // records whose last line was accepted
  output logic [31:0]            cnt_dropped,
  output logic [SQ_AW:0]         fifo_high,
  output logic                   almost_full,    // room for two records or less (book_engine snap_hold)
  output logic                   idle
);
  localparam int L  = 1 + (2 * DMAX + 4) / 5;   // lines per record
  localparam int LW = $clog2(L + 1);
  localparam int SQ = 1 << SQ_AW;

  typedef struct packed {
    logic [SLOT_W-1:0]  slot;
    logic               odd;
    logic [16:0]        sec;
    logic [CH_W-1:0]    ch;
    logic [31:0]        seq;
    logic [3:0]         op;
    logic               stale;
    logic [63:0]        ts;
    logic [3:0]         nb, na;
    logic [DMAX*32-1:0] bp, ap;
    logic [DMAX*44-1:0] bq, aq;
    logic [DMAX*20-1:0] bc, ac;
    logic               lost;
    logic [31:0]        dropped;
  } rec_t;

  // ---------------------------------------------------------------- record FIFO
  rec_t           q_mem [SQ];
  logic [SQ_AW:0] q_wp, q_rp;
  wire  [SQ_AW:0] q_count = q_wp - q_rp;
  wire            q_full  = q_count == (SQ_AW+1)'(SQ);
  wire            q_empty = q_count == '0;
  logic           pend_lost;
  wire            push    = snap_valid && cfg_enable && !q_full;
  wire            drop    = snap_valid && cfg_enable && q_full;

  always_ff @(posedge clk) begin
    if (push)
      q_mem[q_wp[SQ_AW-1:0]] <= '{slot: snap_slot, odd: snap_odd, sec: snap_sec, ch: snap_ch, seq: snap_seq,
                                  op: snap_op, stale: snap_stale, ts: snap_ts, nb: snap_nb, na: snap_na,
                                  bp: snap_bid_price, ap: snap_ask_price, bq: snap_bid_qty, aq: snap_ask_qty,
                                  bc: snap_bid_cnt, ac: snap_ask_cnt, lost: pend_lost, dropped: cnt_dropped};
  end

  // ---------------------------------------------------------------- writer
  rec_t              cur;
  logic              busy;
  logic [LW-1:0]     line;
  logic [63:0]       rec_addr;
  logic [63:0]       tx_ts;
  logic [31:0]       cur_idx;
  logic              last_out;   // the line in wl_* is a record's last
  logic [63:0]       nxt_addr;   // address of the next record's slot
  logic [31:0]       nxt_slot;
  logic [31:0]       ring_mask;  // 2^cfg_ring_log2 - 1, taken while disabled
  wire               off_rst  = !cfg_enable && !busy && !wl_valid;
  wire               room     = rec_started - host_consumed <= ring_mask;
  wire               out_free = !wl_valid || wl_ready;
  // A record starts when the writer is free or its last line is going out
  // this cycle, so records leave back to back (L cycles each).
  wire               start    = (!busy || (out_free && 32'(line) == L - 1)) && !q_empty && room && cfg_enable;

  // Level entry k (bids 0..DMAX-1, then asks), zero past the side's level count.
  /* verilator lint_off UNUSEDSIGNAL */   // r: only the levels are read
  function automatic logic [95:0] entry(input rec_t r, input int k);
    logic [31:0] p;
    logic [43:0] q;
    logic [19:0] c;
    logic        bid, v;
    int          i;
    bid = k < DMAX;
    i = bid ? k : k - DMAX;
    p = bid ? r.bp[32*i +: 32] : r.ap[32*i +: 32];
    q = bid ? r.bq[44*i +: 44] : r.aq[44*i +: 44];
    c = bid ? r.bc[20*i +: 20] : r.ac[20*i +: 20];
    v = 4'(i) < (bid ? r.nb : r.na);
    return v ? {c, q, p} : 96'd0;
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

  logic [511:0] line_data;
  always_comb begin
    line_data = '0;
    if (line == '0) begin
      line_data[0 +: 16]   = 16'(cur.slot);
      line_data[16 +: 8]   = {5'd0, cur.lost, cur.odd, cur.stale};
      line_data[24 +: 8]   = {4'd0, cur.op};
      line_data[32 +: 32]  = {15'd0, cur.sec};
      line_data[64 +: 32]  = cur.seq;
      line_data[96 +: 8]   = 8'(cur.ch);
      line_data[104 +: 8]  = {4'd0, cur.nb};
      line_data[112 +: 8]  = {4'd0, cur.na};
      line_data[120 +: 8]  = 8'(DMAX);
      line_data[128 +: 64] = cur.ts;
      line_data[192 +: 64] = tx_ts;
      line_data[256 +: 32] = cur.dropped;
    end else begin
      for (int j = 0; j < 5; j++)
        for (int ln = 1; ln < L; ln++)
          if (32'(line) == ln && 5 * (ln - 1) + j < 2 * DMAX)
            line_data[96*j +: 96] = entry(cur, 5 * (ln - 1) + j);
    end
    line_data[480 +: 32] = cur_idx;
  end

  always_ff @(posedge clk) begin
    if (rst || off_rst) begin
      q_wp <= '0;
      q_rp <= '0;
      pend_lost <= 1'b0;
      cnt_dropped <= '0;
      fifo_high <= '0;
      almost_full <= 1'b0;
      busy <= 1'b0;
      line <= '0;
      wl_valid <= 1'b0;
      last_out <= 1'b0;
      rec_started <= '0;
      rec_written <= '0;
      nxt_addr <= cfg_base;
      nxt_slot <= '0;
      ring_mask <= (32'd1 << cfg_ring_log2) - 32'd1;
    end else begin
      if (push) begin
        q_wp <= q_wp + 1'b1;
        pend_lost <= 1'b0;
      end
      if (drop) begin
        cnt_dropped <= cnt_dropped + 32'd1;
        pend_lost <= 1'b1;
      end
      if (q_count > fifo_high) fifo_high <= q_count;
      almost_full <= q_count >= (SQ_AW+1)'(SQ - 2);

      if (wl_valid && wl_ready && last_out) rec_written <= rec_written + 32'd1;
      if (out_free) begin
        wl_valid <= busy;
        last_out <= busy && 32'(line) == L - 1;
        if (busy) begin
          wl_data <= line_data;
          wl_addr <= rec_addr + {52'd0, 6'(line), 6'd0};
          line <= line + 1'b1;
          if (32'(line) == L - 1) busy <= 1'b0;
        end
      end
      if (start) begin
        cur <= q_mem[q_rp[SQ_AW-1:0]];
        q_rp <= q_rp + 1'b1;
        busy <= 1'b1;
        line <= '0;
        cur_idx <= rec_started;
        rec_started <= rec_started + 32'd1;
        rec_addr <= nxt_addr;
        if (nxt_slot == ring_mask) begin
          nxt_addr <= cfg_base;
          nxt_slot <= '0;
        end else begin
          nxt_addr <= nxt_addr + 64'(L * 64);
          nxt_slot <= nxt_slot + 32'd1;
        end
        tx_ts <= now_ns;
      end
    end
  end

  assign idle = q_empty && !busy && !wl_valid;

endmodule
