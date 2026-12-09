// OMD-C SF market data path: two MAC ports -> front end (omdc_frontend:
// parsing, A/B arbitration, message decoding) -> event FIFO -> refresh
// recovery (omdc_recovery: gaps and late joins recovered from the refresh
// channel) -> book engine (book_engine: top-N price-level snapshots per book).
//
// The front end has no backpressure (at most one event per cycle); the book
// engine takes one event at a time (several cycles each). The FIFO between
// them holds only the events the book engine uses (order messages, Sequence
// Reset, DR Signal, Refresh Complete, gaps, malformed packets) and absorbs
// bursts. If it is full, events are dropped: from the first drop until there
// is a cycle with room and no new event, every arriving event is dropped, then
// a marker with the meaning of DR Signal status 2 is queued (all books stale;
// every recovery pair starts recovering), on channel 2^CH_W - 1 (reserved: no
// feed channel may use it), in order with the events around it, so no book
// looks valid after messages were lost.
//
// cfg_pause holds the book engine (it finishes the event in hand) and the
// recovery stage so software can rewrite the engine's tables while frames
// keep arriving; the FIFO fills meanwhile. The recovery pairs (cfg_rec_*) are
// written before traffic starts.

module omdc_top
  import omdc_pkg::*;
#(
  parameter int CH_W   = 4,
  parameter int NCH    = 4,
  parameter int MAXH   = 7,
  parameter int NTAB   = 8,
  parameter int FIFO_WORDS = 2048,
  parameter int EVQ_AW = 12,    // event FIFO: 2^EVQ_AW events
  parameter int NREC   = 4,     // refresh recovery pairs
  parameter int REC_AW = 12,    // per pair: 2^REC_AW buffered real-time events
  parameter int SLOT_W = 5,
  parameter int TB     = 15,
  parameter int BB_MAX = 12,
  parameter int NSTASH = 16,
  parameter int DMAX   = 10,
  parameter int LAD_NC = 16,    // price ladder word cache entries
  parameter int LAD_MAXW = 8    // price ladder writes outstanding
) (
  input  logic                    clk,
  input  logic                    rst,
  // MAC port A / B
  input  logic                    a_valid,
  input  logic [31:0]             a_data,
  input  logic [3:0]              a_keep,
  input  logic                    a_last,
  input  logic                    a_err,
  input  logic [63:0]             a_ts,
  input  logic                    b_valid,
  input  logic [31:0]             b_data,
  input  logic [3:0]              b_keep,
  input  logic                    b_last,
  input  logic                    b_err,
  input  logic [63:0]             b_ts,
  // front end configuration
  input  logic                    tab_we,
  input  logic [$clog2(NTAB)-1:0] tab_idx,
  input  logic                    tab_valid,
  input  logic [31:0]             tab_ip,
  input  logic [15:0]             tab_port,
  input  logic [CH_W-1:0]         tab_ch,
  input  logic                    tab_line,
  input  logic [63:0]             cfg_hold_ns,
  input  logic [63:0]             cfg_dedup_ns,
  input  logic [63:0]             now_ns,
  input  logic                    flush,
  input  logic                    time_load,      // pulse: software loaded now_ns
  // book engine configuration (written while the engine is idle: hold it
  // with cfg_pause -- events queue up in the event FIFO meanwhile)
  input  logic                    cfg_pause,
  input  logic                    snap_hold,     // the snapshot consumer is nearly full (book_engine)
  // external price ladder memory (book_engine / price_ladder): byte address, AXI4 master, 64-bit
  input  logic [63:0]             cfg_lad_base,
  output logic [63:0]             m_lad_araddr,
  output logic [7:0]              m_lad_arlen,
  output logic [2:0]              m_lad_arsize,
  output logic [1:0]              m_lad_arburst,
  output logic                    m_lad_arvalid,
  input  logic                    m_lad_arready,
  input  logic [63:0]             m_lad_rdata,
  input  logic [1:0]              m_lad_rresp,
  input  logic                    m_lad_rlast,
  input  logic                    m_lad_rvalid,
  output logic                    m_lad_rready,
  output logic [63:0]             m_lad_awaddr,
  output logic [7:0]              m_lad_awlen,
  output logic [2:0]              m_lad_awsize,
  output logic [1:0]              m_lad_awburst,
  output logic                    m_lad_awvalid,
  input  logic                    m_lad_awready,
  output logic [63:0]             m_lad_wdata,
  output logic [7:0]              m_lad_wstrb,
  output logic                    m_lad_wlast,
  output logic                    m_lad_wvalid,
  input  logic                    m_lad_wready,
  input  logic [1:0]              m_lad_bresp,
  input  logic                    m_lad_bvalid,
  output logic                    m_lad_bready,
  input  logic [3:0]              cfg_depth,
  input  logic [4:0]              cfg_bucket_bits,
  input  logic                    cfg_sec_we,
  input  logic [16:0]             cfg_sec_addr,
  input  logic                    cfg_sec_valid,
  input  logic [SLOT_W-1:0]       cfg_sec_slot,
  input  logic                    cfg_slot_we,
  input  logic [SLOT_W-1:0]       cfg_slot_idx,
  input  logic                    cfg_slot_valid,
  input  logic [16:0]             cfg_slot_sec,
  input  logic [2:0]              cfg_slot_tab,
  input  logic [CH_W-1:0]         cfg_slot_ch,
  input  logic                    cfg_band_we,
  input  logic [2:0]              cfg_band_tab,
  input  logic [3:0]              cfg_band_idx,
  input  logic                    cfg_band_valid,
  input  logic [31:0]             cfg_band_lo,
  input  logic [31:0]             cfg_band_upper,
  input  logic [31:0]             cfg_band_step,
  input  logic [31:0]             cfg_band_base,
  input  logic [32:0]             cfg_band_recip,
  // refresh recovery configuration (pair: refresh channel -> real-time channel)
  input  logic                    cfg_late_join,
  input  logic                    cfg_rec_we,
  input  logic [$clog2(NREC)-1:0] cfg_rec_idx,
  input  logic                    cfg_rec_valid,
  input  logic [CH_W-1:0]         cfg_rec_refresh,
  input  logic [CH_W-1:0]         cfg_rec_rt,
  output logic [NREC-1:0]         rec_live,
  // snapshots
  output logic                    snap_valid,
  output logic [SLOT_W-1:0]       snap_slot,
  output logic                    snap_odd,
  output logic [16:0]             snap_sec,
  output logic [CH_W-1:0]         snap_ch,
  output logic [31:0]             snap_seq,
  output logic [3:0]              snap_op,
  output logic                    snap_stale,
  output logic [63:0]             snap_ts,
  output logic [3:0]              snap_nb,
  output logic [3:0]              snap_na,
  output logic [DMAX*32-1:0]      snap_bid_price,
  output logic [DMAX*44-1:0]      snap_bid_qty,
  output logic [DMAX*20-1:0]      snap_bid_cnt,
  output logic [DMAX*32-1:0]      snap_ask_price,
  output logic [DMAX*44-1:0]      snap_ask_qty,
  output logic [DMAX*20-1:0]      snap_ask_cnt,
  output logic                    idle,          // nothing in flight anywhere
  output logic                    engine_idle,   // the book engine holds no event: with cfg_pause
                                                 // set, its tables may be written
  // counters
  output logic [31:0]             cnt_frames_a, cnt_frames_b,
  output logic [31:0]             cnt_fifo_overflows,   // frames refused by the front end
  output logic [31:0]             cnt_gaps,
  output logic [31:0]             cnt_messages,
  // more front end counters (omdc_frontend)
  output logic [31:0]             cnt_accepted_a, cnt_accepted_b, cnt_frame_errors, cnt_packets,
  output logic [31:0]             cnt_heartbeats, cnt_malformed, cnt_duplicate, cnt_partial, cnt_held,
  output logic [31:0]             cnt_filled, cnt_missing, cnt_hb_gaps, cnt_resets, cnt_dup_resets,
  output logic [31:0]             cnt_reset_plus_one, cnt_late_joins, cnt_dropped_held, cnt_pool_exhausted,
  output logic [31:0]             cnt_store_errors, cnt_short, cnt_bad_side, cnt_malformed_stream,
  output logic [31:0]             cnt_ev_queued,        // events into the event FIFO (markers included)
  output logic [31:0]             cnt_ev_dropped,       // events dropped at the full event FIFO
  output logic [31:0]             cnt_ev_markers,       // all-books-stale markers queued
  output logic [EVQ_AW:0]         ev_fifo_high,         // event FIFO high-water mark
  output logic [31:0]             cnt_unsubscribed,
  output logic [31:0]             cnt_adds,
  output logic [31:0]             cnt_modifies,
  output logic [31:0]             cnt_deletes,
  output logic [31:0]             cnt_unknown_order,
  output logic [31:0]             cnt_duplicate_add,
  output logic [31:0]             cnt_side_mismatch,
  output logic [31:0]             cnt_bad_price,
  output logic [31:0]             cnt_market_orders,
  output logic [31:0]             cnt_table_full,
  output logic [31:0]             cnt_book_clears,
  output logic [31:0]             cnt_snapshots,
  output logic [31:0]             cnt_stash_used,
  output logic [31:0]             cnt_stash_high,
  output logic [31:0]             cnt_kicks,
  output logic [31:0]             cnt_busy_cycles,
  output logic [31:0]             cnt_line_b_events,   // events of packets delivered by line B (table line bit)
  output logic [31:0]             cnt_lad_reads,
  output logic [31:0]             cnt_lad_writes,
  output logic [31:0]             cnt_lad_errors,
  output logic [31:0]             cnt_lad_stalls,
  output logic [31:0]             cnt_rec_late_joins,
  output logic [31:0]             cnt_rec_gaps,
  output logic [31:0]             cnt_rec_drs,
  output logic [31:0]             cnt_rec_recovered,
  output logic [31:0]             cnt_rec_snapshots_complete,
  output logic [31:0]             cnt_rec_snapshots_too_old,
  output logic [31:0]             cnt_rec_snapshots_broken,
  output logic [31:0]             cnt_rec_refresh_applied,
  output logic [31:0]             cnt_rec_refresh_ignored,
  output logic [31:0]             cnt_rec_buffered,
  output logic [31:0]             cnt_rec_buffered_applied,
  output logic [31:0]             cnt_rec_buffered_discarded,
  output logic [31:0]             cnt_rec_buffer_restarts
);
  // ---------------------------------------------------------------- front end
  logic              ev_valid, ev_line, fe_idle;
  logic [3:0]        ev_op;
  logic [CH_W-1:0]   ev_ch;
  logic [31:0]       ev_seq, ev_sec, ev_price, ev_qty, ev_aux;
  logic [63:0]       ev_id, ev_ts;
  logic [15:0]       ev_side;

  /* verilator lint_off PINCONNECTEMPTY */
  omdc_frontend #(.CH_W(CH_W), .NCH(NCH), .MAXH(MAXH), .NTAB(NTAB), .FIFO_WORDS(FIFO_WORDS)) u_fe (
    .clk, .rst,
    .a_valid, .a_data, .a_keep, .a_last, .a_err, .a_ts,
    .b_valid, .b_data, .b_keep, .b_last, .b_err, .b_ts,
    .tab_we, .tab_idx, .tab_valid, .tab_ip, .tab_port, .tab_ch, .tab_line,
    .cfg_hold_ns, .cfg_dedup_ns, .now_ns, .flush, .time_load,
    .ev_valid, .ev_op, .ev_ch, .ev_line, .ev_seq, .ev_type(), .ev_size(), .ev_sec, .ev_id, .ev_price, .ev_qty,
    .ev_side, .ev_aux, .ev_aux64(), .ev_ts, .idle(fe_idle),
    .cnt_frames_a, .cnt_frames_b, .cnt_accepted_a, .cnt_accepted_b, .cnt_frame_errors, .cnt_fifo_overflows,
    .cnt_packets, .cnt_heartbeats, .cnt_malformed, .cnt_duplicate, .cnt_partial, .cnt_held,
    .cnt_filled, .cnt_gaps, .cnt_missing, .cnt_hb_gaps, .cnt_resets, .cnt_dup_resets,
    .cnt_reset_plus_one, .cnt_late_joins, .cnt_dropped_held, .cnt_pool_exhausted, .cnt_store_errors,
    .cnt_messages, .cnt_short, .cnt_bad_side, .cnt_malformed_stream);
  /* verilator lint_on PINCONNECTEMPTY */

  // Which line wins the arbitration (the channel table's line bit): events of
  // packets delivered by line B, the rest came from line A.
  always_ff @(posedge clk)
    if (rst) cnt_line_b_events <= '0;
    else if (ev_valid && ev_line) cnt_line_b_events <= cnt_line_b_events + 32'd1;

  // ---------------------------------------------------------------- event FIFO
  typedef struct packed {
    logic [3:0]      op;
    logic [CH_W-1:0] ch;
    logic [31:0]     seq;
    logic [31:0]     sec;
    logic [63:0]     id;
    logic [31:0]     price;
    logic [31:0]     qty;
    logic [15:0]     side;
    logic [31:0]     aux;
    logic [63:0]     ts;
  } bev_t;

  localparam int EVQ = 1 << EVQ_AW;
  localparam int PW  = $clog2(NREC);
  typedef struct packed {
    bev_t            ev;
    logic [2*PW+1:0] m;   // the recovery pairs of ev.ch {rp_hit, rp, tp_hit, tp}, looked up at push
  } qent_t;
  qent_t           q_mem [EVQ];
  logic [EVQ_AW:0] q_wp, q_rp;
  // Fill count and full/empty as registers (the subtract and compares put
  // ahead of push/pop -> pointer update: 2.85 ns); the late push/pop only
  // select between the outcomes compared ahead.
  logic [EVQ_AW:0] q_count;
  logic            q_full, q_empty;
  logic            lost;

  wire fwd = ev_valid && (ev_op == OP_ADD || ev_op == OP_MODIFY || ev_op == OP_DELETE || ev_op == OP_ADD_ODD ||
                          ev_op == OP_DELETE_ODD || ev_op == OP_SEQ_RESET || ev_op == OP_DR ||
                          ev_op == OP_REFRESH_END || ev_op == OP_GAP || ev_op == OP_MALFORMED);
  wire bev_t in_ev = '{op: ev_op, ch: ev_ch, seq: ev_seq, sec: ev_sec, id: ev_id, price: ev_price, qty: ev_qty,
                       side: ev_side, aux: ev_aux, ts: ev_ts};
  wire bev_t marker = '{op: OP_DR, ch: '1, aux: 32'd2, default: '0};

  logic rc_in_valid, rc_in_ready, rc_idle;
  wire  qent_t q_head = q_mem[q_rp[EVQ_AW-1:0]];
  wire  bev_t  head = q_head.ev;
  logic [2*PW+1:0] push_m;
  assign rc_in_valid = !q_empty && !cfg_pause;
  wire  pop = rc_in_valid && rc_in_ready;

  logic            push;
  bev_t            push_ev;
  always_comb begin
    push = 1'b0;
    push_ev = in_ev;
    if (fwd) begin
      push = !q_full && !lost;
    end else if (lost && !q_full) begin
      push = 1'b1;
      push_ev = marker;
    end
  end

`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && (q_count != q_wp - q_rp || q_full != (q_count == (EVQ_AW+1)'(EVQ)) || q_empty != (q_count == '0)))
      $error("omdc_top: event queue count flags differ");
`endif

  always_ff @(posedge clk) begin
    if (push) q_mem[q_wp[EVQ_AW-1:0]] <= '{ev: push_ev, m: push_m};
    if (rst) begin
      q_wp <= '0;
      q_rp <= '0;
      q_count <= '0;
      q_full <= 1'b0;
      q_empty <= 1'b1;
      lost <= 1'b0;
      cnt_ev_queued <= '0;
      cnt_ev_dropped <= '0;
      cnt_ev_markers <= '0;
      ev_fifo_high <= '0;
    end else begin
      q_wp <= q_wp + (EVQ_AW+1)'(push);
      q_rp <= q_rp + (EVQ_AW+1)'(pop);
      if (push != pop) begin
        q_count <= push ? q_count + 1'b1 : q_count - 1'b1;
        q_full  <= push && q_count == (EVQ_AW+1)'(EVQ - 1);
        q_empty <= pop && q_count == (EVQ_AW+1)'(1);
      end
      if (push) cnt_ev_queued <= cnt_ev_queued + 32'd1;
      if (fwd && !push) begin
        cnt_ev_dropped <= cnt_ev_dropped + 32'd1;
        lost <= 1'b1;
      end else if (push && !fwd) begin
        cnt_ev_markers <= cnt_ev_markers + 32'd1;
        lost <= 1'b0;
      end
      if (q_count > ev_fifo_high) ev_fifo_high <= q_count;
    end
  end

  // ---------------------------------------------------------------- refresh recovery
  logic            rc_out_valid, be_valid, be_ready, be_idle;
  bev_t            be_ev;
  assign be_valid = rc_out_valid && !cfg_pause;

  omdc_recovery #(.CH_W(CH_W), .NREC(NREC), .BUF_AW(REC_AW)) u_rc (
    .clk, .rst,
    .in_valid(rc_in_valid), .in_ready(rc_in_ready), .in_op(head.op), .in_ch(head.ch), .in_seq(head.seq),
    .in_sec(head.sec), .in_id(head.id), .in_price(head.price), .in_qty(head.qty), .in_side(head.side),
    .in_aux(head.aux), .in_ts(head.ts),
    .in_rp_hit(q_head.m[2*PW+1]), .in_rp(q_head.m[2*PW -: PW]), .in_tp_hit(q_head.m[PW]), .in_tp(q_head.m[PW-1:0]),
    .mq_ch(push_ev.ch), .mq_rp_hit(push_m[2*PW+1]), .mq_rp(push_m[2*PW -: PW]), .mq_tp_hit(push_m[PW]),
    .mq_tp(push_m[PW-1:0]),
    .out_valid(rc_out_valid), .out_ready(be_ready && !cfg_pause), .out_op(be_ev.op), .out_ch(be_ev.ch),
    .out_seq(be_ev.seq), .out_sec(be_ev.sec), .out_id(be_ev.id), .out_price(be_ev.price), .out_qty(be_ev.qty),
    .out_side(be_ev.side), .out_aux(be_ev.aux), .out_ts(be_ev.ts),
    .cfg_late_join, .cfg_rec_we, .cfg_rec_idx, .cfg_rec_valid, .cfg_rec_refresh, .cfg_rec_rt,
    .idle(rc_idle), .live(rec_live),
    .cnt_late_joins(cnt_rec_late_joins), .cnt_gaps(cnt_rec_gaps), .cnt_drs(cnt_rec_drs),
    .cnt_recovered(cnt_rec_recovered), .cnt_snapshots_complete(cnt_rec_snapshots_complete),
    .cnt_snapshots_too_old(cnt_rec_snapshots_too_old), .cnt_snapshots_broken(cnt_rec_snapshots_broken),
    .cnt_refresh_applied(cnt_rec_refresh_applied), .cnt_refresh_ignored(cnt_rec_refresh_ignored),
    .cnt_buffered(cnt_rec_buffered), .cnt_buffered_applied(cnt_rec_buffered_applied),
    .cnt_buffered_discarded(cnt_rec_buffered_discarded), .cnt_buffer_restarts(cnt_rec_buffer_restarts));

  // ---------------------------------------------------------------- book engine
  book_engine #(.CH_W(CH_W), .SLOT_W(SLOT_W), .TB(TB), .BB_MAX(BB_MAX), .NSTASH(NSTASH), .DMAX(DMAX),
                .LAD_NC(LAD_NC), .LAD_MAXW(LAD_MAXW)) u_be (
    .clk, .rst,
    .in_valid(be_valid), .in_ready(be_ready), .snap_hold, .in_op(be_ev.op), .in_ch(be_ev.ch), .in_seq(be_ev.seq),
    .in_sec(be_ev.sec), .in_id(be_ev.id), .in_price(be_ev.price), .in_qty(be_ev.qty), .in_side(be_ev.side),
    .in_aux(be_ev.aux), .in_ts(be_ev.ts),
    .cfg_depth, .cfg_bucket_bits, .cfg_sec_we, .cfg_sec_addr, .cfg_sec_valid, .cfg_sec_slot,
    .cfg_slot_we, .cfg_slot_idx, .cfg_slot_valid, .cfg_slot_sec, .cfg_slot_tab, .cfg_slot_ch,
    .cfg_band_we, .cfg_band_tab, .cfg_band_idx, .cfg_band_valid, .cfg_band_lo, .cfg_band_upper, .cfg_band_step,
    .cfg_band_base, .cfg_band_recip,
    .snap_valid, .snap_slot, .snap_odd, .snap_sec, .snap_ch, .snap_seq, .snap_op, .snap_stale, .snap_ts,
    .snap_nb, .snap_na, .snap_bid_price, .snap_bid_qty, .snap_bid_cnt, .snap_ask_price, .snap_ask_qty,
    .snap_ask_cnt, .idle(be_idle),
    .cfg_lad_base,
    .m_lad_araddr, .m_lad_arlen, .m_lad_arsize, .m_lad_arburst, .m_lad_arvalid, .m_lad_arready, .m_lad_rdata,
    .m_lad_rresp, .m_lad_rlast, .m_lad_rvalid, .m_lad_rready, .m_lad_awaddr, .m_lad_awlen, .m_lad_awsize,
    .m_lad_awburst, .m_lad_awvalid, .m_lad_awready, .m_lad_wdata, .m_lad_wstrb, .m_lad_wlast, .m_lad_wvalid,
    .m_lad_wready, .m_lad_bresp, .m_lad_bvalid, .m_lad_bready,
    .cnt_lad_reads, .cnt_lad_writes, .cnt_lad_errors, .cnt_lad_stalls,
    .cnt_unsubscribed, .cnt_adds, .cnt_modifies, .cnt_deletes, .cnt_unknown_order, .cnt_duplicate_add,
    .cnt_side_mismatch, .cnt_bad_price, .cnt_market_orders, .cnt_table_full, .cnt_book_clears, .cnt_snapshots,
    .cnt_stash_used, .cnt_stash_high, .cnt_kicks, .cnt_busy_cycles);

  assign idle = fe_idle && q_empty && !lost && rc_idle && be_idle;
  assign engine_idle = be_idle;

endmodule
