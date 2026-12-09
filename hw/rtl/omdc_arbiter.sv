// OMD-C A/B line arbitration (message level), the RTL of omdc::Arbiter.
//
// Two input ports (one per physical line) deliver UDP payloads with meta
// (channel, line, length, rx timestamp). The arbiter takes one packet at a
// time, reads the 16-byte OMD packet header (plus the first message header and
// 4 more bytes, to recognise a Sequence Reset and its NewSeqNo), and decides
// exactly as omdc::Arbiter::on_packet does:
//
//   heartbeat (MsgCount 0)  SeqNum >= next: a placeholder slot keyed SeqNum + 1
//   Sequence Reset          clear the channel's slots, deliver, next = NewSeqNo
//                           (or SeqNum + MsgCount); the other line's copy within
//                           cfg_dedup_ns is dropped
//   channel not synced      late join: deliver, next = SeqNum + MsgCount
//   after a reset           data numbered NewSeqNo + 1 is accepted
//   SeqNum+MsgCount <= next duplicate: drop
//   SeqNum <= next          deliver, skipping next - SeqNum messages; then drain
//   SeqNum > next           hold: store the packet in a slot (a held copy is
//                           replaced only by one with more messages); more than
//                           MAXH slots on the channel declares the oldest hole lost
//
// Draining replays held packets that have become contiguous (from slot
// memory). After every packet all channels are scanned: a hole older than
// cfg_hold_ns is declared lost (gap) and the held packets behind it replayed.
// `flush` declares every remaining hole lost (omdc::Arbiter::finish). Time is
// the largest rx timestamp seen or `now_ns`, whichever is later; `time_load`
// (software set the clock, possibly backwards) forgets the largest seen.
// Both `now_ns` and `time_load` are registered on entry (the arbiter's clock
// is a cycle late), so whether the clock moved is known from registers.
//
// Throughput: a packet delivered in order costs its words plus about four
// cycles (header read in two cycles, decision, end); a duplicate costs about
// five cycles once its frame has been received (the rest of the frame is
// dropped in one cycle). Both lines at full line rate are thus sustained for
// in-order traffic; packets held out of order cost their words twice.
// Ports are served oldest rx timestamp first.
//
// Output: a token stream for the message splitter, one token per cycle:
// START (packet context), WORD (message bytes, packet bytes 16..PktSize-1,
// 4 per word) and GAP. There is always at least one idle cycle after a
// packet's last WORD token.
//
// Not checked here (cut-through): that the messages fit PktSize. The splitter
// detects it while the packet streams and reports MALFORMED for the messages
// it could not deliver; omdc::Arbiter, which sees whole packets, drops such a
// packet before delivering anything. Well-formed packets behave identically.

module omdc_arbiter
  import omdc_pkg::*;
#(
  parameter int CH_W  = 4,
  parameter int NCH   = 4,                    // channels (ids 0..NCH-1)
  parameter int MAXH  = 7,                    // held packets per channel (omdc::ArbiterConfig::max_held_packets)
  parameter int NSLOT = NCH * (MAXH + 1) + 1, // slot pool (never runs out with this size)
  parameter int WPS   = 512                   // words per slot (2 KiB >= 1500-byte packets)
) (
  input  logic              clk,
  input  logic              rst,
  input  logic [63:0]       cfg_hold_ns,
  input  logic [63:0]       cfg_dedup_ns,
  input  logic [63:0]       now_ns,
  input  logic              flush,
  input  logic              time_load,    // software loaded the clock: forget the times seen so far
  // two input ports: meta FIFO + data FIFO heads
  input  logic [1:0]        meta_empty,
  input  logic [CH_W-1:0]   meta_ch_0, meta_ch_1,
  input  logic              meta_line_0, meta_line_1,
  input  logic [15:0]       meta_len_0, meta_len_1,
  input  logic [63:0]       meta_ts_0, meta_ts_1,
  output logic [1:0]        meta_pop,
  input  logic [3:0]        data_avail_0, data_avail_1,  // thermometer: [k] = more than k words available (k < 4)
  input  logic [4*34-1:0]   data_heads_0, data_heads_1,  // oldest 4 words {err, last, data}
  output logic [2:0]        data_pop_n_0, data_pop_n_1,  // words consumed this cycle
  input  logic              data_fend_0, data_fend_1,    // the head frame has been received completely
  output logic              data_drop_0, data_drop_1,    // discard the rest of the head frame
  // token stream to the splitter
  output logic              tok_valid,
  output logic [1:0]        tok_kind,     // 0 START, 1 WORD, 2 GAP
  output logic [CH_W-1:0]   tok_ch,
  output logic              tok_line,
  output logic [31:0]       tok_seq,      // START: SeqNum of the packet; GAP: first lost
  output logic [7:0]        tok_skip,
  output logic [7:0]        tok_mc,
  output logic [15:0]       tok_psize,
  output logic [63:0]       tok_ts,
  output logic [31:0]       tok_data,
  output logic              tok_last,
  output logic              tok_err,
  output logic [31:0]       tok_gap_last,
  output logic [1:0]        tok_cause,
  output logic              idle,
  // counters (omdc::DecodeStats names)
  output logic [31:0]       cnt_packets,
  output logic [31:0]       cnt_heartbeats,
  output logic [31:0]       cnt_malformed,
  output logic [31:0]       cnt_duplicate,
  output logic [31:0]       cnt_partial,
  output logic [31:0]       cnt_held,
  output logic [31:0]       cnt_filled,
  output logic [31:0]       cnt_gaps,
  output logic [31:0]       cnt_missing,
  output logic [31:0]       cnt_hb_gaps,
  output logic [31:0]       cnt_resets,
  output logic [31:0]       cnt_dup_resets,
  output logic [31:0]       cnt_reset_plus_one,
  output logic [31:0]       cnt_late_joins,
  output logic [31:0]       cnt_dropped_held,
  output logic [31:0]       cnt_pool_exhausted,
  output logic [31:0]       cnt_store_errors
);

  localparam int NCHA = 1 << CH_W;  // channel state is indexed by the full channel id
  localparam int SW  = $clog2(NSLOT);
  localparam int WW  = $clog2(WPS);
  localparam int MAXLEN = WPS * 4;
  localparam logic [1:0] TK_START = 2'd0, TK_WORD = 2'd1, TK_GAP = 2'd2;

  typedef enum logic [3:0] {
    S_IDLE, S_HDR, S_PRE, S_DECIDE, S_WALK, S_POST, S_OVF, S_GAP,
    S_DFIND, S_RSTART, S_RWALK, S_DEND, S_SCAN
  } state_t;
  typedef enum logic [1:0] { M_DROP, M_STREAM, M_STORE } mode_t;
  typedef enum logic [1:0] { P_NONE, P_DRAIN, P_COMMIT, P_OVF } post_t;

  state_t state;
  mode_t  mode;
  post_t  post;

  // ---------------------------------------------------------------- current packet
  logic            sel;            // input port
  logic [CH_W-1:0] p_ch;
  logic            p_line;
  logic [15:0]     p_len;
  logic [63:0]     p_ts;
  logic [14:0]     nw;             // words in the packet
  logic [31:0]     hdr [6];        // first six words
  logic [2:0]      nhdr;
  logic            hdr_last_seen;  // the packet's last word is among hdr[]
  logic            hdr_err;
  logic [14:0]     wi;             // walk index (word of the packet)
  logic [14:0]     wl;             // nw - wi (wi <= nw always)
  logic            fifo_last_done; // the packet's last FIFO word has been consumed
  logic [14:0]     fw;             // words covering PktSize
  logic [14:0]     fw_m1;          // fw - 1
  logic            wi_ge_fw;       // wi >= fw, registered: set where a walk leaves M_DROP, unused in it
  logic [31:0]     sseq;
  logic [7:0]      smc, sskip;
  logic [15:0]     spsize;
  logic [SW-1:0]   st_slot;        // STORE: target slot
  logic            st_replace;     // STORE: replaces st_old
  logic [SW-1:0]   st_old;
  logic            st_err;

  // ---------------------------------------------------------------- channels
  logic [31:0] ch_next      [NCHA];
  logic        ch_after_rst [NCHA];
  logic        ch_have_rst  [NCHA];
  logic [31:0] ch_rst_seq   [NCHA];
  logic [63:0] ch_rst_ns    [NCHA];
  logic        ch_hole      [NCHA];  // hole_since != 0
  logic        any_hole;
  always_comb begin
    any_hole = 1'b0;
    for (int c = 0; c < NCHA; c++) any_hole |= ch_hole[c];
  end
  logic [63:0] ch_hole_since[NCHA];
  logic        ch_hole_hb   [NCHA];

  // ---------------------------------------------------------------- hold slots
  logic          s_valid [NSLOT];
  logic [CH_W-1:0] s_ch  [NSLOT];
  logic [31:0]   s_sn    [NSLOT];
  logic [7:0]    s_cnt   [NSLOT];   // 0 = heartbeat placeholder
  logic          s_line  [NSLOT];
  logic [63:0]   s_rx    [NSLOT];
  logic [15:0]   s_psize [NSLOT];
  logic [31:0]   mem [NSLOT * WPS];
  logic [31:0]   mem_rdata;

  // ---------------------------------------------------------------- misc state
  logic [CH_W-1:0] cur_ch;          // channel the slot search looks at
  logic [63:0]     now;
  logic [63:0]     drain_now;
  logic            progressed;
  logic [1:0]      gap_cause;
  logic            scan_flush;
  logic            scan_clean;      // a full scan found nothing to do since the last change
  logic            flush_done;
  logic [SW-1:0]   r_slot;
  logic [14:0]     r_issue, r_fw;
  logic            r_pv, r_plast;   // replay read pipeline

  // ---------------------------------------------------------------- input mux
  wire [3:0]      in_cnt       = sel ? data_avail_1 : data_avail_0;  // thermometer: in_cnt[k] = more than k words
  wire [4*34-1:0] in_heads     = sel ? data_heads_1 : data_heads_0;
  wire [31:0]     in_word      = in_heads[31:0];
  wire            in_last      = in_heads[32];
  wire            in_err       = in_heads[33];
  wire            in_avail     = in_cnt[0];
  wire            in_fend      = sel ? data_fend_1 : data_fend_0;
  // The next packet is chosen one cycle ahead from the meta heads (a head
  // changes only when S_IDLE pops it, after which the arbiter is busy for
  // several cycles, or when an empty FIFO receives a packet, seen a cycle
  // later).
  wire            pick_sel_c   = meta_empty[0] || (!meta_empty[1] && meta_ts_1 < meta_ts_0);  // oldest first
  wire [15:0]     pick_len_c   = pick_sel_c ? meta_len_1 : meta_len_0;
  logic           pick, pick_sel, pick_line, pick_bad;
  logic [15:0]    pick_len;
  logic [63:0]    pick_ts;
  logic [CH_W-1:0] pick_ch;
  logic [14:0]    pick_nw;
  always_ff @(posedge clk) begin
    pick      <= (!meta_empty[0] || !meta_empty[1]) && !(state == S_IDLE && pick) && !rst;
    pick_sel  <= pick_sel_c;
    pick_len  <= pick_len_c;
    pick_ts   <= pick_sel_c ? meta_ts_1 : meta_ts_0;
    pick_line <= pick_sel_c ? meta_line_1 : meta_line_0;
    pick_ch   <= pick_sel_c ? meta_ch_1 : meta_ch_0;
    // per port, from that port's length: the timestamp compare only selects
    pick_nw   <= pick_sel_c ? 15'((meta_len_1 + 16'd3) >> 2) : 15'((meta_len_0 + 16'd3) >> 2);
    pick_bad  <= pick_sel_c ? meta_len_1 < 16'd16 || meta_len_1 > 16'(MAXLEN)
                            : meta_len_0 < 16'd16 || meta_len_0 > 16'(MAXLEN);
  end

  // ---------------------------------------------------------------- slot search (for cur_ch)
  // A registered reduction tree over the slots: level 0 compares every slot
  // with cur_ch (and the hold key), each level halves the candidates, and
  // every second level (and the last) is a register, so a result appears
  // SRCH_LAT cycles after its inputs settle. Writers of the slots or cur_ch
  // set s_wait, writers of the header (key) set k_wait; a state that uses a
  // result waits for srch_ok / key_ok.
  localparam int LV = $clog2(NSLOT);
  localparam int NL = 1 << LV;
  // leaf match register + tree registers + the result flags (or the key) register
  localparam int SRCH_LAT = (LV + 1) / 2 + 2;
  // srch_min_rx (only S_DEND reads it, through dend_q) settles RX_LAT cycles
  // after the last cycle with s_wait != 0 (r_wait).
  localparam int RX_LAT = LV + 1;
  typedef struct packed { logic v; logic [SW-1:0] i; logic [31:0] sn; logic [7:0] cnt; } mn_t;
  typedef struct packed { logic v; logic [63:0] rx; } rx_t;
  typedef struct packed { logic v; logic [SW-1:0] i; logic [7:0] cnt; } ix_t;

  logic          srch_any;
  logic [SW-1:0] srch_min;     // slot with the smallest sequence number (lowest index on a tie)
  logic [31:0]   srch_min_sn;
  logic [7:0]    srch_min_cnt;
  logic [63:0]   srch_min_rx;  // smallest rx timestamp among the channel's slots
  logic [SW:0]   srch_count;
  logic          free_any;
  logic [SW-1:0] free_idx;     // lowest free slot
  logic [31:0]   key;
  logic          key_found;
  logic [SW-1:0] key_idx;      // highest matching slot
  logic [7:0]    key_cnt;
  logic [2:0]    s_wait, k_wait, r_wait;
  wire           srch_ok = s_wait == 3'd0;
  // ch_next[cur_ch], one cycle late, and its compares with the search result
  // one cycle later. Their readers (S_GAP, S_DFIND) wait for srch_ok, and
  // every change of cur_ch or of ch_next[cur_ch] before them sets s_wait (or
  // lies at least three cycles back).
  logic [31:0]   cn_q;
  logic          f_ahead;    // srch_min_sn > cn_q (a hole before the first held packet)
  logic          f_covered;  // srch_min_sn + srch_min_cnt <= cn_q
  logic          f_partial;  // cn_q != srch_min_sn
  logic [31:0]   f_missing;  // srch_min_sn - cn_q
  logic [7:0]    f_skip;
  wire           key_ok  = srch_ok && k_wait == 3'd0;

  // packet header fields (valid in S_DECIDE)
  wire [15:0] h_psize = hdr[0][15:0];
  wire [7:0]  h_mc    = hdr[0][23:16];
  wire [31:0] h_sn    = hdr[1];
  wire [15:0] h_fsize = hdr[4][15:0];
  wire [15:0] h_ftype = hdr[4][31:16];
  wire [31:0] h_newseq = hdr[5];
  // The hold key, registered: header writes set k_wait, which covers it.
  always_ff @(posedge clk) key <= (h_mc == 8'd0) ? h_sn + 32'd1 : h_sn;

  // Leaf match bits, registered: slot n holds a packet of cur_ch / with the key.
  logic [NSLOT-1:0] leaf_m, leaf_k;
  always_ff @(posedge clk)
    for (int n = 0; n < NSLOT; n++) begin
      leaf_m[n] <= s_valid[n] && s_ch[n] == cur_ch;
      leaf_k[n] <= s_valid[n] && s_ch[n] == cur_ch && s_sn[n] == key;
    end

  // Level l has NL >> l nodes (g_lvl[l].o_*); level 0 is one leaf per slot.
  for (genvar l = 0; l <= LV; l++) begin : g_lvl
    /* verilator lint_off UNUSEDSIGNAL */  // odd levels below the root: the even level above reads l-2
    mn_t         o_mn  [NL >> l];
    /* verilator lint_on UNUSEDSIGNAL */
    rx_t         o_rx  [NL >> l];
    ix_t         o_key [NL >> l];
    ix_t         o_fr  [NL >> l];
    logic [SW:0] o_cnt [NL >> l];
    if (l == 0) begin : g_leaf
      always_comb
        for (int n = 0; n < NL; n++) begin
          if (n < NSLOT) begin
            logic m;
            m = leaf_m[n];
            o_mn[n]  = '{v: m, i: SW'(n), sn: s_sn[n], cnt: s_cnt[n]};
            o_rx[n]  = '{v: m, rx: s_rx[n]};
            o_key[n] = '{v: leaf_k[n], i: SW'(n), cnt: s_cnt[n]};
            o_fr[n]  = '{v: !s_valid[n], i: SW'(n), cnt: 8'd0};
            o_cnt[n] = (SW+1)'(m);
          end else begin
            o_mn[n]  = '0;
            o_rx[n]  = '0;
            o_key[n] = '0;
            o_fr[n]  = '0;
            o_cnt[n] = '0;
          end
        end
    end else begin : g_node
      mn_t         c_mn  [NL >> l];
      rx_t         c_rx  [NL >> l];
      ix_t         c_key [NL >> l];
      ix_t         c_fr  [NL >> l];
      logic [SW:0] c_cnt [NL >> l];
      if (l % 2 == 0) begin : g_mn4
        // The smallest sequence number straight from the registered level
        // l-2: four candidates, their six compares side by side, then one
        // selection (two chained 32-bit compares do not fit a cycle).
        // Same result as two levels of pairs: lowest index on a tie.
        always_comb
          for (int n = 0; n < (NL >> l); n++) begin
            mn_t x [4];
            logic le [4][4];  // le[i][j], i < j: x[i].sn <= x[j].sn
            logic [3:0] win;
            for (int i = 0; i < 4; i++) x[i] = g_lvl[l-2].o_mn[4*n+i];
            for (int i = 0; i < 4; i++)
              for (int j = 0; j < 4; j++) le[i][j] = i < j && x[i].sn <= x[j].sn;
            for (int i = 0; i < 4; i++) begin
              win[i] = x[i].v;
              for (int j = 0; j < 4; j++)
                if (j < i) win[i] = win[i] && (!x[j].v || !le[j][i]);
                else if (j > i) win[i] = win[i] && (!x[j].v || le[i][j]);
            end
            c_mn[n] = win[1] ? x[1] : win[2] ? x[2] : win[3] ? x[3] : x[0];
          end
      end else begin : g_mn2
        always_comb
          for (int n = 0; n < (NL >> l); n++) begin
            mn_t a, b;
            a = g_lvl[l-1].o_mn[2*n];
            b = g_lvl[l-1].o_mn[2*n+1];
            c_mn[n] = (b.v && (!a.v || b.sn < a.sn)) ? b : a;
          end
      end
      always_comb
        for (int n = 0; n < (NL >> l); n++) begin
          rx_t ra, rb;
          ra = g_lvl[l-1].o_rx[2*n];
          rb = g_lvl[l-1].o_rx[2*n+1];
          c_rx[n] = (rb.v && (!ra.v || rb.rx < ra.rx)) ? rb : ra;
          c_key[n] = g_lvl[l-1].o_key[2*n+1].v ? g_lvl[l-1].o_key[2*n+1] : g_lvl[l-1].o_key[2*n];
          c_fr[n] = g_lvl[l-1].o_fr[2*n].v ? g_lvl[l-1].o_fr[2*n] : g_lvl[l-1].o_fr[2*n+1];
          c_cnt[n] = g_lvl[l-1].o_cnt[2*n] + g_lvl[l-1].o_cnt[2*n+1];
        end
      // The 64-bit rx minimum is registered at every level (RX_LAT).
      always_ff @(posedge clk) o_rx <= c_rx;
      if (l % 2 == 0 || l == LV) begin : g_reg
        always_ff @(posedge clk) begin
          o_mn <= c_mn;
          o_key <= c_key;
          o_fr <= c_fr;
          o_cnt <= c_cnt;
        end
      end else begin : g_comb
        assign o_mn = c_mn;
        assign o_key = c_key;
        assign o_fr = c_fr;
        assign o_cnt = c_cnt;
      end
    end
  end

  assign srch_any     = g_lvl[LV].o_mn[0].v;
  assign srch_min     = g_lvl[LV].o_mn[0].i;
  assign srch_min_sn  = g_lvl[LV].o_mn[0].sn;
  assign srch_min_cnt = g_lvl[LV].o_mn[0].cnt;
  assign srch_min_rx  = g_lvl[LV].o_rx[0].rx;
  assign srch_count   = g_lvl[LV].o_cnt[0];
  assign key_found    = g_lvl[LV].o_key[0].v;
  assign key_idx      = g_lvl[LV].o_key[0].i;
  assign key_cnt      = g_lvl[LV].o_key[0].cnt;
  assign free_any     = g_lvl[LV].o_fr[0].v;
  assign free_idx     = g_lvl[LV].o_fr[0].i;

  // ---------------------------------------------------------------- decision (S_DECIDE)
  // The channel's state is read during S_HDR (p_ch is fixed by then), the
  // comparisons are registered in S_PRE, and S_DECIDE acts on flags.
  logic [31:0] r_next, r_next1, r_rst_seq;
  logic        r_after_rst, r_have_rst;
  logic [63:0] r_since_rst;
  wire        is_reset_c = h_mc != 8'd0 && nhdr >= 3'd5 && h_ftype == T_SEQ_RESET && h_fsize >= 16'd8;
  wire        plus_one_c = r_after_rst && h_sn == r_next1;
  wire [31:0] eff_next_c = plus_one_c ? h_sn : r_next;
  wire [31:0] h_last_c   = h_sn + {24'd0, h_mc};
  logic [31:0] eff_next, h_last, ns_reset;
  logic        c_zero;   // the channel's next expected seq is 0 (not joined)
  logic        is_reset, bad_hdr, dedup, plus_one, dup_pkt, in_order, hb_new;
  logic        h_hb, h_mc1;   // MsgCount 0 (heartbeat) / 1, registered in S_PRE
  wire [14:0] h_fw       = 15'((h_psize + 16'd3) >> 2);
  // S_DECIDE waits for the slot search only on the branches that use it.
  wire        dec_hold   = !c_zero && !dup_pkt && !in_order;
  // key_cnt >= h_mc through a register: S_DECIDE's held branch reads it once
  // the key result has been valid for a cycle (h_mc is stable since S_HDR).
  logic       key_ge, key_ok_q;
  always_ff @(posedge clk) begin
    key_ge   <= key_cnt >= h_mc;
    key_ok_q <= key_ok;
  end
  wire        dec_stall  = !bad_hdr && ((h_hb && !key_ok) || (is_reset && !dedup && !srch_ok) ||
                                        (!h_hb && !is_reset && dec_hold && !(key_ok && key_ok_q)));

  // ---------------------------------------------------------------- word consumption
  logic [2:0] hdr_rem;    // header words still wanted: min(nw, 6) - nhdr
  // Header words: up to four per cycle, stopping at the packet's last word.
  logic [2:0] hdr_n;
  logic       hdr_n_last, hdr_n_err;
  logic       hdr_end;    // = hdr_n_last || hdr_n == hdr_rem, per word taken (not after the count)
  always_comb begin
    logic stop;
    stop = 1'b0;
    hdr_n = 3'd0;
    hdr_n_last = 1'b0;
    hdr_n_err = 1'b0;
    hdr_end = hdr_rem == 3'd0;
    for (int k = 0; k < 4; k++)
      if (!stop && in_cnt[k] && 3'(k) < hdr_rem) begin
        hdr_n = 3'(k + 1);
        hdr_end = in_heads[34*k + 32] || 3'(k + 1) == hdr_rem;
        if (in_heads[34*k + 32]) begin
          hdr_n_last = 1'b1;
          hdr_n_err = in_heads[34*k + 33];
          stop = 1'b1;
        end
      end
  end
  wire        hdr_take   = state == S_HDR && hdr_n != 3'd0;
  // wl < 8 (wl[14:3] == 0), as its own register, set with every wl update:
  // the 12-bit test sat in front of walk_done -> skip mode -> the pop count.
  logic       wl_small;
  logic [14:0] wl_hdr;  // nw - nhdr (S_PRE): the words after the header, for S_DECIDE
  // wi against the header words (nhdr <= 6) without a 15-bit compare.
  wire        wi_hdr     = wi[14:3] == '0 && wi[2:0] < nhdr;           // wi < nhdr
  wire        wi_hlast   = wi[14:3] == '0 && wi[2:0] == nhdr - 3'd1;   // wi == nhdr - 1
  wire        walk_done  = (wl_small && wl[2:0] == 3'd0) || (!wi_hdr && hdr_last_seen) || fifo_last_done;
  // Words nobody needs (a dropped packet, bytes after PktSize) are skipped up
  // to four per cycle, stopping at the packet's last word.
  wire        skip_mode  = state == S_WALK && !walk_done && !wi_hdr && (mode == M_DROP || wi_ge_fw);
  logic [2:0] skip_n;
  logic       skip_last;
  logic       skip_wl;    // = wl_small && skip_n == wl[2:0], per word taken
  always_comb begin
    logic stop;
    stop = 1'b0;
    skip_n = 3'd0;
    skip_last = 1'b0;
    skip_wl = wl_small && wl[2:0] == 3'd0;
    for (int k = 0; k < 4; k++)
      if (!stop && in_cnt[k] && (!wl_small || wl[2:0] > 3'(k))) begin
        skip_n = 3'(k + 1);
        skip_wl = wl_small && wl[2:0] == 3'(k + 1);
        if (in_heads[34*k + 32]) begin
          skip_last = 1'b1;
          stop = 1'b1;
        end
      end
  end
  // wl - k for every skip count, from registers alone: the skip count (late,
  // from the FIFO's heads) only selects.
  logic [14:0] wl_less [8];
  logic [7:0]  wl_less_small;
  always_comb
    for (int k = 0; k < 8; k++) begin
      wl_less[k] = k <= 4 ? wl - 15'(k) : wl;
      wl_less_small[k] = wl_less[k][14:3] == 12'd0;
    end
  wire        skip_drop  = skip_mode && in_fend;  // the whole frame is in: drop the rest at once
  wire        walk_fifo  = state == S_WALK && !walk_done && !skip_mode && !wi_hdr;
  wire        walk_take  = walk_fifo && in_avail;
  wire        walk_step  = state == S_WALK && !walk_done && !skip_mode && (wi_hdr || in_avail);
  wire [31:0] walk_word  = wi_hdr ? hdr[wi[2:0]] : in_word;
  wire        walk_wlast = wi_hdr ? (hdr_last_seen && wi_hlast) : in_last;
  wire        walk_werr  = wi_hdr ? (walk_wlast && hdr_err) : in_err;
  // This cycle's step ends the walk (S_POST follows directly).
  wire        walk_fin   = skip_mode ? (skip_drop || skip_last || skip_wl)  // skip_n <= wl
                                     : walk_step && ((wl_small && wl[2:1] == 2'd0) || (walk_take && in_last) ||
                                                     (wi_hlast && hdr_last_seen));

`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && state == S_DECIDE && wl_hdr != nw - {12'd0, nhdr}) $error("omdc_arbiter: wl_hdr differs");
  always_ff @(posedge clk)
    if (!rst && ns > now && !ns_mv) $error("omdc_arbiter: clock ahead of now without ns_mv");
  always_ff @(posedge clk)
    if (!rst && scan_conclusive && !(due_now == now_in || scan_flush || !any_hole))
      $error("omdc_arbiter: scan conclusive with the clock moved");
  always_ff @(posedge clk)
    if (!rst && state == S_WALK && mode != M_DROP && wi_ge_fw != (wi >= fw))
      $error("omdc_arbiter: wi_ge_fw differs");
  always_ff @(posedge clk)
    if (!rst && (skip_wl != (wl_small && skip_n == wl[2:0]) ||
                 (hdr_n != 3'd0 && hdr_end != (hdr_n_last || hdr_n == hdr_rem))))
      $error("omdc_arbiter: per-word end flags differ");
  always_ff @(posedge clk)
    if (!rst && state == S_WALK && wl_small != (wl[14:3] == 12'd0)) $error("omdc_arbiter: wl_small differs");
`endif

  always_comb begin
    logic [2:0] n;
    meta_pop = 2'b00;
    if (state == S_IDLE && pick) meta_pop[pick_sel] = 1'b1;
    n = hdr_take ? hdr_n : walk_take ? 3'd1 : (skip_mode && !skip_drop) ? skip_n : 3'd0;
    data_pop_n_0 = sel ? 3'd0 : n;
    data_pop_n_1 = sel ? n : 3'd0;
    data_drop_0 = skip_drop && !sel;
    data_drop_1 = skip_drop && sel;
  end

  // The clock, a cycle late (ns, tl), and whether it moved: now catches up
  // with ns every cycle (now(t) >= ns(t-1) but after a load), so ns > now
  // only in a cycle where ns moved or a load reset now (ns_mv, registered).
  logic [63:0] ns;
  logic        tl, ns_mv;
  always_ff @(posedge clk) begin
    ns <= now_ns;
    tl <= time_load;
    ns_mv <= now_ns != ns || tl;
    if (rst) begin
      ns <= '0;
      tl <= 1'b0;
      ns_mv <= 1'b1;
    end
  end
  wire [63:0] now_in = ns > now ? ns : now;

  // Expiry scan, all channels at once (omdc::Arbiter::expire / finish). A
  // channel has a pending hole exactly when it holds slots, so ch_hole stands
  // for "held is not empty". The lowest due channel goes first (the model's
  // channel order is irrelevant: channels are independent). Two register
  // stages (age, then compare); writers of ch_hole / ch_hole_since /
  // scan_flush set d_wait, and a scan uses the flags once d_wait is 0. A scan
  // that finds nothing proves the channels clean only if `now` has not moved
  // since the flags were computed (due_now).
  logic [63:0]     due_age [NCH];
  logic            due_h1 [NCH];
  logic            due_fl1;
  logic [63:0]     due_now1, due_now;
  logic [NCH-1:0]  due_f;
  logic [1:0]      d_wait;
  wire             due_ok = d_wait == 2'd0;
  logic            due_any;
  logic [CH_W-1:0] due_ch;
  always_ff @(posedge clk) begin
    for (int c = 0; c < NCH; c++) begin
      due_age[c] <= now_in - ch_hole_since[c];
      due_h1[c] <= ch_hole[c];
      due_f[c] <= due_h1[c] && (due_fl1 || due_age[c] >= cfg_hold_ns);
    end
    due_fl1 <= scan_flush;
    due_now1 <= now_in;
    due_now <= due_now1;
  end
  always_comb begin
    due_any = 1'b0;
    due_ch = '0;
    for (int c = NCH - 1; c >= 0; c--)
      if (due_f[c]) begin
        due_any = 1'b1;
        due_ch = CH_W'(c);
      end
  end
  // Conclusive: the flags were computed at the current time, or no channel
  // holds packets (then nothing can become due however the clock moves).
  // due_now == now_in, from registers: with the clock still, now_in = now
  // (a moving clock only makes a scan inconclusive: another scan follows).
  wire scan_conclusive = (!ns_mv && due_now == now) || scan_flush || !any_hole;
  wire [63:0] dend_since = srch_min_rx < drain_now ? srch_min_rx : drain_now;
  logic [63:0] dend_q;   // dend_since (0 -> 1), registered

  assign idle = state == S_IDLE && !pick && meta_empty == 2'b11 && scan_clean && (!flush || flush_done);

  // ---------------------------------------------------------------- slot memory
  logic          mem_we;
  logic [SW+WW-1:0] mem_waddr, mem_raddr;
  logic          mem_re;
  assign mem_we    = state == S_WALK && mode == M_STORE && walk_step && !wi_ge_fw;
  assign mem_waddr = {st_slot, wi[WW-1:0]};
  assign mem_re    = state == S_RWALK && r_issue < r_fw;
  assign mem_raddr = {r_slot, r_issue[WW-1:0]};
  always_ff @(posedge clk) begin
    if (mem_we) mem[mem_waddr] <= walk_word;
    if (mem_re) mem_rdata <= mem[mem_raddr];
  end

  // ---------------------------------------------------------------- main FSM
  task automatic note_hole(input logic [CH_W-1:0] c, input logic [63:0] ts, input logic hb);
    if (!ch_hole[c]) begin
      d_wait <= 2'd2;
      ch_hole[c] <= 1'b1;
      ch_hole_since[c] <= ts == 64'd0 ? 64'd1 : ts;
      ch_hole_hb[c] <= hb;
    end
  endtask

  // Packet delivered from the line (S_DECIDE): START token, then its words.
  task automatic set_wl(input logic [14:0] v);
    wl <= v;
    wl_small <= v[14:3] == 12'd0;
  endtask

  task automatic start_stream(input logic [7:0] skip);
    tok_valid <= 1'b1;
    tok_kind <= TK_START;
    tok_ch <= p_ch;
    tok_line <= p_line;
    tok_seq <= h_sn;
    tok_skip <= skip;
    tok_mc <= h_mc;
    tok_psize <= h_psize;
    tok_ts <= p_ts;
    mode <= M_STREAM;
    wi <= 15'd4;
    wi_ge_fw <= h_fw <= 15'd4;  // with fw <= h_fw (S_DECIDE)
    set_wl(nw - 15'd4);
  endtask

  // omdc::Arbiter::expire after a packet, when the packet changed no slots.
  // clean: nothing due (scan_clean is set at the end of the cycle if the scan
  // was conclusive).
  task automatic scan_now(output logic clean);
    clean = 1'b0;
    if (!due_ok) begin
      state <= S_SCAN;
    end else if (due_any) begin
      cur_ch <= due_ch;
      s_wait <= 3'(SRCH_LAT);
      gap_cause <= GAP_HOLD_TIMEOUT;
      state <= S_GAP;
    end else begin
      clean = 1'b1;
      state <= S_IDLE;
    end
  endtask

  always_ff @(posedge clk) begin
    logic sc_set;   // a scan found nothing due this cycle (scan_clean if conclusive)
    sc_set = 1'b0;
    if (rst) begin
      state <= S_IDLE;
      now <= '0;
      scan_clean <= 1'b0;
      flush_done <= 1'b0;
      tok_valid <= 1'b0;
      r_pv <= 1'b0;
      cur_ch <= '0;
      s_wait <= 3'(SRCH_LAT);
      k_wait <= 3'(SRCH_LAT);
      r_wait <= 3'(RX_LAT);
      d_wait <= 2'd2;
      for (int c = 0; c < NCHA; c++) begin
        ch_next[c] <= '0;
        ch_after_rst[c] <= 1'b0;
        ch_have_rst[c] <= 1'b0;
        ch_hole[c] <= 1'b0;
      end
      for (int i = 0; i < NSLOT; i++) s_valid[i] <= 1'b0;
      {cnt_packets, cnt_heartbeats, cnt_malformed, cnt_duplicate, cnt_partial, cnt_held, cnt_filled, cnt_gaps,
       cnt_missing, cnt_hb_gaps, cnt_resets, cnt_dup_resets, cnt_reset_plus_one, cnt_late_joins, cnt_dropped_held,
       cnt_pool_exhausted, cnt_store_errors} <= '0;
    end else begin
      tok_valid <= 1'b0;
      cn_q <= ch_next[cur_ch];
      f_ahead <= srch_min_sn > cn_q;
      f_covered <= srch_min_sn + {24'd0, srch_min_cnt} <= cn_q;
      f_partial <= cn_q != srch_min_sn;
      f_missing <= srch_min_sn - cn_q;
      f_skip <= 8'(cn_q - srch_min_sn);
      if (ns > now) now <= ns;
      if (!flush) flush_done <= 1'b0;
      if (s_wait != 3'd0) s_wait <= s_wait - 3'd1;
      if (k_wait != 3'd0) k_wait <= k_wait - 3'd1;
      if (s_wait != 3'd0) r_wait <= 3'(RX_LAT);
      else if (r_wait != 3'd0) r_wait <= r_wait - 3'd1;
      dend_q <= dend_since == 64'd0 ? 64'd1 : dend_since;
      if (d_wait != 2'd0) d_wait <= d_wait - 2'd1;

      case (state)
        // ------------------------------------------------------------ pick a packet / background scans
        S_IDLE: begin
          if (pick) begin
            sel <= pick_sel;
            p_ch <= pick_ch;
            cur_ch <= pick_ch;
            if (pick_ch != cur_ch) s_wait <= 3'(SRCH_LAT);
            p_line <= pick_line;
            p_len <= pick_len;
            p_ts <= pick_ts;
            if (pick_ts > now_in) now <= pick_ts;
            nw <= pick_nw;
            hdr_rem <= (pick_nw < 15'd6) ? pick_nw[2:0] : 3'd6;
            nhdr <= '0;
            hdr_last_seen <= 1'b0;
            hdr_err <= 1'b0;
            fifo_last_done <= 1'b0;
            scan_clean <= 1'b0;
            scan_flush <= 1'b0;
            if (scan_flush) d_wait <= 2'd2;
            cnt_packets <= cnt_packets + 32'd1;
            if (pick_bad) begin
              cnt_malformed <= cnt_malformed + 32'd1;
              mode <= M_DROP;
              post <= P_NONE;
              wi <= '0;
              set_wl(pick_nw);
              state <= S_WALK;
            end else begin
              state <= S_HDR;
            end
          end else if (flush && !flush_done) begin
            scan_flush <= 1'b1;
            if (!scan_flush) d_wait <= 2'd2;
            state <= S_SCAN;
          end else if (!scan_clean) begin
            scan_flush <= 1'b0;
            if (scan_flush) d_wait <= 2'd2;
            state <= S_SCAN;
          end
        end

        // ------------------------------------------------------------ header words
        S_HDR: begin
          if (hdr_take) begin
            for (int k = 0; k < 4; k++)
              if (3'(k) < hdr_n) hdr[nhdr + 3'(k)] <= in_heads[34*k +: 32];
            nhdr <= nhdr + hdr_n;
            hdr_rem <= hdr_rem - hdr_n;
            k_wait <= 3'(SRCH_LAT);
            if (hdr_n_last) begin
              hdr_last_seen <= 1'b1;
              hdr_err <= hdr_n_err;
            end
            if (hdr_end) state <= S_PRE;
          end
          r_next <= ch_next[p_ch];
          r_next1 <= ch_next[p_ch] + 32'd1;
          r_after_rst <= ch_after_rst[p_ch];
          r_have_rst <= ch_have_rst[p_ch];
          r_rst_seq <= ch_rst_seq[p_ch];
          r_since_rst <= p_ts > ch_rst_ns[p_ch] ? p_ts - ch_rst_ns[p_ch] : 64'd0;
        end

        S_PRE: begin
          wl_hdr <= nw - {12'd0, nhdr};   // nw and nhdr are final once S_HDR ends
          c_zero <= r_next == 32'd0;
          is_reset <= is_reset_c;
          bad_hdr <= nhdr < 3'd4 || (hdr_last_seen && hdr_err) || h_psize < 16'd16 || h_psize > p_len ||
                     (h_mc != 8'd0 && h_psize < 16'd20) || (is_reset_c && (h_psize < 16'd24 || nhdr < 3'd6));
          dedup <= r_have_rst && h_sn == r_rst_seq && r_since_rst < cfg_dedup_ns;
          plus_one <= plus_one_c;
          eff_next <= eff_next_c;
          h_last <= h_last_c;
          // eff_next_c is h_sn or r_next: both compares in parallel, then select
          dup_pkt <= plus_one_c ? h_last_c <= h_sn : h_last_c <= r_next;
          in_order <= plus_one_c || h_sn <= r_next;
          hb_new <= r_next != 32'd0 && h_sn >= r_next && h_sn != 32'hFFFF_FFFF;
          ns_reset <= h_mc == 8'd1 ? h_newseq : h_last_c;
          h_hb <= h_mc == 8'd0;
          h_mc1 <= h_mc == 8'd1;
          state <= S_DECIDE;
        end

        // ------------------------------------------------------------ omdc::Arbiter::on_packet
        S_DECIDE: if (!dec_stall) begin
          mode <= M_DROP;
          post <= P_NONE;
          wi <= {12'd0, nhdr};
          set_wl(wl_hdr);
          fw <= h_fw;
          fw_m1 <= h_fw - 15'd1;
          sseq <= h_sn;
          smc <= h_mc;
          spsize <= h_psize;
          sskip <= '0;
          st_err <= 1'b0;
          state <= S_WALK;
          if (bad_hdr) begin
            cnt_malformed <= cnt_malformed + 32'd1;
          end else if (h_hb) begin
            cnt_heartbeats <= cnt_heartbeats + 32'd1;
            if (hb_new && !key_found) begin
              if (free_any) begin
                s_wait <= 3'(SRCH_LAT);
                s_valid[free_idx] <= 1'b1;
                s_ch[free_idx] <= p_ch;
                s_sn[free_idx] <= h_sn + 32'd1;
                s_cnt[free_idx] <= 8'd0;
                s_line[free_idx] <= p_line;
                s_rx[free_idx] <= p_ts;
                s_psize[free_idx] <= 16'd0;
                note_hole(p_ch, p_ts, 1'b1);
                post <= P_OVF;
              end else begin
                cnt_pool_exhausted <= cnt_pool_exhausted + 32'd1;
              end
            end
          end else if (is_reset) begin
            if (dedup) begin
              cnt_dup_resets <= cnt_dup_resets + 32'd1;
            end else begin
              cnt_resets <= cnt_resets + 32'd1;
              cnt_dropped_held <= cnt_dropped_held + 32'(srch_count);
              for (int i = 0; i < NSLOT; i++)
                if (s_ch[i] == p_ch) s_valid[i] <= 1'b0;
              s_wait <= 3'(SRCH_LAT);
              if (ch_hole[p_ch]) d_wait <= 2'd2;
              ch_hole[p_ch] <= 1'b0;
              ch_next[p_ch] <= ns_reset;
              ch_after_rst[p_ch] <= h_mc1;
              ch_have_rst[p_ch] <= 1'b1;
              ch_rst_seq[p_ch] <= h_sn;
              ch_rst_ns[p_ch] <= p_ts;
              start_stream(8'd0);
            end
          end else if (c_zero) begin
            cnt_late_joins <= cnt_late_joins + 32'd1;
            ch_next[p_ch] <= h_last;
            start_stream(8'd0);
          end else begin
            if (ch_after_rst[p_ch]) begin
              ch_after_rst[p_ch] <= 1'b0;
              if (plus_one) cnt_reset_plus_one <= cnt_reset_plus_one + 32'd1;
            end
            if (dup_pkt) begin
              cnt_duplicate <= cnt_duplicate + 32'd1;
              ch_next[p_ch] <= eff_next;
            end else if (in_order) begin
              if (eff_next != h_sn) cnt_partial <= cnt_partial + 32'd1;
              ch_next[p_ch] <= h_last;
              post <= P_DRAIN;
              start_stream(8'(eff_next - h_sn));
            end else begin
              cnt_held <= cnt_held + 32'd1;
              ch_next[p_ch] <= eff_next;
              note_hole(p_ch, p_ts, 1'b0);
              if (key_found && key_ge) begin
                post <= P_OVF;  // the held copy already covers as much
              end else if (free_any) begin
                mode <= M_STORE;
                post <= P_COMMIT;
                st_slot <= free_idx;
                st_replace <= key_found;
                st_old <= key_idx;
                wi <= '0;
                set_wl(nw);
                wi_ge_fw <= h_fw == '0;
              end else begin
                cnt_pool_exhausted <= cnt_pool_exhausted + 32'd1;
              end
            end
          end
        end

        // ------------------------------------------------------------ stream / store / drop the words
        S_WALK: begin
          if (walk_done) begin
            state <= S_POST;
          end else if (skip_mode) begin
            // wi stays: skip mode lasts to the end of the walk (mode is
            // fixed, wi >= fw and !wi_hdr stay true) and nothing reads wi
            // after it; wl still counts down to the packet's end.
            wl <= wl_less[skip_n];
            wl_small <= wl_less_small[skip_n];
            if (skip_last || skip_drop) fifo_last_done <= 1'b1;
            if (walk_fin) state <= S_POST;
          end else if (walk_step) begin
            if (mode == M_STREAM && !wi_ge_fw) begin
              tok_valid <= 1'b1;
              tok_kind <= TK_WORD;
              tok_data <= walk_word;
              tok_last <= wi == fw_m1 || walk_wlast;
              tok_err <= walk_werr;
            end
            if (mode == M_STORE && !wi_ge_fw && (walk_werr || (walk_wlast && wi != fw_m1))) st_err <= 1'b1;
            if (walk_take && in_last) fifo_last_done <= 1'b1;
            wi <= wi + 15'd1;
            wl <= wl_less[1];
            wl_small <= wl_less_small[1];
            if (wi == fw_m1) wi_ge_fw <= 1'b1;
            if (walk_fin) state <= S_POST;
          end
        end

        S_POST: begin
          case (post)
            P_DRAIN: if (srch_ok) begin
              if (srch_any) begin
                drain_now <= p_ts;
                progressed <= 1'b0;
                state <= S_DFIND;
              end else begin
                if (ch_hole[cur_ch]) d_wait <= 2'd2;
                ch_hole[cur_ch] <= 1'b0;  // nothing held (kept consistent)
                scan_now(sc_set);
              end
            end
            P_COMMIT: begin
              if (st_err) begin
                cnt_store_errors <= cnt_store_errors + 32'd1;
                scan_now(sc_set);
              end else begin
                s_wait <= 3'(SRCH_LAT);
                s_valid[st_slot] <= 1'b1;
                s_ch[st_slot] <= p_ch;
                s_sn[st_slot] <= sseq;
                s_cnt[st_slot] <= smc;
                s_line[st_slot] <= p_line;
                s_rx[st_slot] <= p_ts;
                s_psize[st_slot] <= spsize;
                if (st_replace) s_valid[st_old] <= 1'b0;
                state <= S_OVF;
              end
            end
            P_OVF: state <= S_OVF;
            default: scan_now(sc_set);
          endcase
        end

        S_OVF: if (srch_ok) begin
          if (srch_count > (SW+1)'(MAXH)) begin
            gap_cause <= GAP_OVERFLOW;
            state <= S_GAP;
          end else begin
            state <= S_SCAN;
          end
        end

        // ------------------------------------------------------------ omdc::Arbiter::declare_gap
        S_GAP: if (srch_ok) begin
          if (srch_any && f_ahead) begin
            cnt_gaps <= cnt_gaps + 32'd1;
            cnt_missing <= cnt_missing + f_missing;
            tok_valid <= 1'b1;
            tok_kind <= TK_GAP;
            tok_ch <= cur_ch;
            tok_seq <= cn_q;
            tok_gap_last <= srch_min_sn - 32'd1;
            if (gap_cause == GAP_HOLD_TIMEOUT && ch_hole_hb[cur_ch]) begin
              tok_cause <= GAP_HEARTBEAT;
              cnt_hb_gaps <= cnt_hb_gaps + 32'd1;
            end else begin
              tok_cause <= gap_cause;
            end
            ch_next[cur_ch] <= srch_min_sn;
            s_wait <= 3'd2;   // cn_q and the flags follow
          end
          if (ch_hole[cur_ch]) d_wait <= 2'd2;
          ch_hole[cur_ch] <= 1'b0;
          drain_now <= now_in;
          progressed <= 1'b0;
          state <= S_DFIND;
        end

        // ------------------------------------------------------------ omdc::Arbiter::drain
        S_DFIND: if (srch_ok) begin
          if (!srch_any || f_ahead) begin
            state <= S_DEND;
          end else begin
            progressed <= 1'b1;
            s_wait <= 3'(SRCH_LAT);
            if (srch_min_cnt == 8'd0) begin
              s_valid[srch_min] <= 1'b0;  // heartbeat placeholder reached
            end else if (f_covered) begin
              cnt_duplicate <= cnt_duplicate + 32'd1;
              s_valid[srch_min] <= 1'b0;
            end else begin
              if (f_partial) cnt_partial <= cnt_partial + 32'd1;
              sskip <= f_skip;
              ch_next[cur_ch] <= srch_min_sn + {24'd0, srch_min_cnt};
              r_slot <= srch_min;
              state <= S_RSTART;
            end
          end
        end

        S_RSTART: begin
          tok_valid <= 1'b1;
          tok_kind <= TK_START;
          tok_ch <= cur_ch;
          tok_line <= s_line[r_slot];
          tok_seq <= s_sn[r_slot];
          tok_skip <= sskip;
          tok_mc <= s_cnt[r_slot];
          tok_psize <= s_psize[r_slot];
          tok_ts <= s_rx[r_slot];
          r_issue <= 15'd4;
          r_fw <= 15'((s_psize[r_slot] + 16'd3) >> 2);
          r_pv <= 1'b0;
          state <= S_RWALK;
        end

        S_RWALK: begin
          r_pv <= mem_re;
          r_plast <= r_issue == r_fw - 15'd1;
          if (mem_re) r_issue <= r_issue + 15'd1;
          if (r_pv) begin
            tok_valid <= 1'b1;
            tok_kind <= TK_WORD;
            tok_data <= mem_rdata;
            tok_last <= r_plast;
            tok_err <= 1'b0;
          end
          if (!mem_re && !r_pv) begin
            s_valid[r_slot] <= 1'b0;
            s_wait <= 3'(SRCH_LAT);
            state <= S_DFIND;
          end
        end

        S_DEND: if (srch_ok && r_wait == 3'd0) begin
          if (!srch_any) begin
            if (progressed && ch_hole[cur_ch]) cnt_filled <= cnt_filled + 32'd1;
            if (ch_hole[cur_ch]) d_wait <= 2'd2;
            ch_hole[cur_ch] <= 1'b0;
          end else if (progressed) begin
            d_wait <= 2'd2;
            // A new hole is at the front; known since its packet arrived.
            ch_hole[cur_ch] <= 1'b1;
            ch_hole_since[cur_ch] <= dend_q;
            ch_hole_hb[cur_ch] <= srch_min_cnt == 8'd0;
          end
          state <= S_SCAN;
        end

        // ------------------------------------------------------------ omdc::Arbiter::expire / finish
        S_SCAN: if (due_ok) begin
          if (due_any) begin
            cur_ch <= due_ch;
            s_wait <= 3'(SRCH_LAT);
            gap_cause <= scan_flush ? GAP_END : GAP_HOLD_TIMEOUT;
            state <= S_GAP;
          end else begin
            if (scan_flush) flush_done <= 1'b1;
            else sc_set = 1'b1;
            state <= S_IDLE;
          end
        end

        default: state <= S_IDLE;
      endcase
      // A conclusive clean scan; otherwise time only matters while some
      // channel holds packets (a hole that may become due): with none, a
      // clean scan stays clean as the clock runs (ns_mv: maybe moved).
      if (sc_set && scan_conclusive) scan_clean <= 1'b1;
      else if (ns_mv && any_hole) scan_clean <= 1'b0;
      // Software loaded the clock (possibly backwards): the times seen so far
      // no longer compare with it. Holes opened before the load age from
      // their old stamps (a backwards load declares them lost at once).
      if (tl) begin
        now <= '0;
        scan_clean <= 1'b0;
      end
    end
  end

endmodule
