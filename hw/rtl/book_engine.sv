// Book engine (plan phase 3): normalized OMD-C order events -> top-N
// price-level snapshots. The RTL of hwmodel::BookEngine
// (include/obl/hwmodel/book_engine.hpp), which specifies every rule and
// output; this file only adds structure and timing.
//
// No order queues: per book side and tick, the total quantity and the order
// count (a price-volume book built from the order-level feed).
//
// Storage
//   sec_mem    SecurityCode -> {valid, slot}                         2^17 words
//   slot_mem   slot -> {valid, SecurityCode, spread table, channel}  RAM
//   slot_gen   slot -> generation                                     RAM, 9 read ports
//   band regs  8 spread tables x 16 bands (price <-> tick)
//   tab0/tab1  order table (order_table: URAM, read latency TBL_LAT), 2^BB_MAX
//              buckets x 4 ways; the stash in registers. An entry holds the
//              slot, not the SecurityCode (key = slot, odd, OrderId): 139 bits
//              with SLOT_W = 12, so a bucket is 8 URAMs wide
//   cache_mem  per book (slot, odd): top-N levels of both sides {tick, price,
//              qty, count} -- exactly the last published state
//   stale_mem  per book: stale flag as last published
//   lad_mem    per book side and tick: {qty, count}
//   l0_mem     per book side, 64 ticks per word: level non-empty
//   l1_mem     per book side: L0 word non-empty. Clearing a book zeroes only
//              its L1 words; L0 words and levels behind a zero bit are stale
//              and read as empty (lazy clear).
//
// One event at a time (in_ready while idle), so consecutive events on one
// order or book see each other's writes without forwarding:
//   order event  IDLE SEC TRD LOOK LOOK2 LOOK3 DEC [INS | kicks]
//                LVL LVL2 LVL3 LVL4 CA0 CA1 CA2 [refill] PUB
// IDLE hashes the OrderId bytes, SEC adds the book bytes (tabulation hash,
// key_hash_tab.svh) and issues the bucket reads; TRD waits TBL_LAT cycles.
// LOOK compares keys, LOOK2 checks the generations of the ways read (slot_gen
// read with the buckets' slots), LOOK3 picks the match and the stash entries
// that could refill a freed way. Price -> tick runs alongside from TRD (band
// compare, index, fields, x * recip and q * step in two stages each; an Add's
// DEC waits for it), tick -> price from DEC (or the refill) to CA2. A kick
// is KICK (write, take the evicted entry), KH (its hashes), KRD (TBL_LAT),
// KG (generations), KCHK, KACT. The level update reads in LVL, registers in
// LVL2, adds in LVL3 and writes the ladder and bitmaps in LVL4; CA0 compares
// the level with the cached side, CA1 works out where each entry comes from,
// CA2 moves them. A level entering the top N goes into the cache directly; a
// cached level that empties while the cache is full is replaced by the next
// level found through the bitmaps (refill: the L0 word of the cache's worst
// tick, else the nearest L1 bit and its L0 word, then the ladder entry). A
// snapshot goes out when a book's cache or stale flag changed. The snapshot
// output has no valid/ready handshake; instead snap_hold (the consumer is
// nearly full) keeps the engine from taking an event and stops a book walk
// before its next snapshot; the event in hand still publishes its one
// snapshot. So while snap_hold stays high at most one more snapshot comes, and
// a consumer that raises it (registered) with room for two loses nothing.
//
// Sequence Reset / DR / gaps / recovery ops walk the books (one per cycle,
// two when clearing) and emit snapshots in slot order. Clearing a slot
// increments its generation: order table entries carry the generation they
// were stored in and count only while it is current (no table scan). A quiet
// channel (between RECOVERY begin and live) publishes nothing; RECOVERY live
// publishes all its books. After reset the engine zeroes its memories (INIT,
// 2^17 cycles) before accepting configuration or events (idle low).

module book_engine
  import omdc_pkg::*;
#(
  parameter int CH_W   = 4,
  parameter int SLOT_W = 5,    // 2^SLOT_W slots, each a board-lot and an odd-lot book
  parameter int TB     = 15,   // tick bits (hwmodel Config::tick_bits)
  parameter int BB_MAX = 17,   // max bucket bits (cfg_bucket_bits <= BB_MAX): 2 x 2^17 x 4 = 1M entries
  parameter int TBL_LAT = 4,   // order table read latency (URAM cascade pipeline), >= 1
  parameter int NSTASH = 16,
  parameter int DMAX   = 10    // max depth (1 <= cfg_depth <= DMAX)
) (
  input  logic                   clk,
  input  logic                   rst,
  // events (omdc_decode fields)
  input  logic                   in_valid,
  output logic                   in_ready,
  input  logic                   snap_hold,     // the snapshot consumer is nearly full
  input  logic [3:0]             in_op,
  input  logic [CH_W-1:0]        in_ch,
  input  logic [31:0]            in_seq,
  input  logic [31:0]            in_sec,
  input  logic [63:0]            in_id,
  input  logic [31:0]            in_price,
  input  logic [31:0]            in_qty,
  input  logic [15:0]            in_side,
  input  logic [31:0]            in_aux,
  input  logic [63:0]            in_ts,
  // configuration (while idle)
  input  logic [3:0]             cfg_depth,
  input  logic [4:0]             cfg_bucket_bits,
  input  logic                   cfg_sec_we,
  input  logic [16:0]            cfg_sec_addr,
  input  logic                   cfg_sec_valid,
  input  logic [SLOT_W-1:0]      cfg_sec_slot,
  input  logic                   cfg_slot_we,
  input  logic [SLOT_W-1:0]      cfg_slot_idx,
  input  logic                   cfg_slot_valid,
  input  logic [16:0]            cfg_slot_sec,
  input  logic [2:0]             cfg_slot_tab,
  input  logic [CH_W-1:0]        cfg_slot_ch,
  input  logic                   cfg_band_we,
  input  logic [2:0]             cfg_band_tab,
  input  logic [3:0]             cfg_band_idx,
  input  logic                   cfg_band_valid,
  input  logic [31:0]            cfg_band_lo,
  input  logic [31:0]            cfg_band_upper,
  input  logic [31:0]            cfg_band_step,
  input  logic [31:0]            cfg_band_base,
  input  logic [32:0]            cfg_band_recip,
  // snapshots
  output logic                   snap_valid,
  output logic [SLOT_W-1:0]      snap_slot,
  output logic                   snap_odd,
  output logic [16:0]            snap_sec,
  output logic [CH_W-1:0]        snap_ch,
  output logic [31:0]            snap_seq,
  output logic [3:0]             snap_op,
  output logic                   snap_stale,
  output logic [63:0]            snap_ts,
  output logic [3:0]             snap_nb,
  output logic [3:0]             snap_na,
  output logic [DMAX*32-1:0]     snap_bid_price,
  output logic [DMAX*44-1:0]     snap_bid_qty,
  output logic [DMAX*20-1:0]     snap_bid_cnt,
  output logic [DMAX*32-1:0]     snap_ask_price,
  output logic [DMAX*44-1:0]     snap_ask_qty,
  output logic [DMAX*20-1:0]     snap_ask_cnt,
  output logic                   idle,
  // counters (hwmodel::Counters)
  output logic [31:0]            cnt_unsubscribed,
  output logic [31:0]            cnt_adds,
  output logic [31:0]            cnt_modifies,
  output logic [31:0]            cnt_deletes,
  output logic [31:0]            cnt_unknown_order,
  output logic [31:0]            cnt_duplicate_add,
  output logic [31:0]            cnt_side_mismatch,
  output logic [31:0]            cnt_bad_price,
  output logic [31:0]            cnt_market_orders,
  output logic [31:0]            cnt_table_full,
  output logic [31:0]            cnt_book_clears,
  output logic [31:0]            cnt_snapshots,
  output logic [31:0]            cnt_stash_used,
  output logic [31:0]            cnt_stash_high,
  output logic [31:0]            cnt_kicks,
  output logic [31:0]            cnt_busy_cycles   // cycles neither idle nor in INIT
);
  localparam int NSLOT   = 1 << SLOT_W;
  localparam int NBOOK   = 2 * NSLOT;
  localparam int BK_W    = SLOT_W + 1;         // book: {slot, odd}
  localparam int BS_W    = SLOT_W + 2;         // book side: {slot, odd, side}
  localparam int WI_W    = TB - 6;             // L0 word index bits
  localparam int L1W     = 1 << WI_W;          // L0 words per book side
  localparam int GW      = L1W < 64 ? L1W : 64;  // refill L1 search: groups of GW bits
  localparam int NG      = L1W / GW;
  localparam int NBUCK   = 1 << BB_MAX;
  localparam int MAXKICK = 16;                 // hwmodel kMaxKicks
  localparam int GEN_W   = 12;                 // hwmodel kGenBits
  localparam int NCHAN   = 1 << CH_W;
  localparam int PR_DONE = 9;                  // price -> tick pipeline: result valid this many cycles after start
  localparam int PV_DONE = 7;                  // tick -> price pipeline

  `include "key_hash_tab.svh"

  // ---------------------------------------------------------------- types
  typedef struct packed {
    logic              valid;
    logic              odd;
    logic [63:0]       id;
    logic [SLOT_W-1:0] slot;
    logic              side;    // 1 = offer
    logic              market;
    logic [TB-1:0]     tick;
    logic [31:0]       qty;
    logic [GEN_W-1:0]  gen;
  } ent_t;
  localparam int EW = $bits(ent_t);
  if (EW > 144) begin : g_ew_check  // two 72-bit URAM words (SLOT_W <= 17 with TB = 15)
    $error("order table entry wider than 144 bits");
  end

  typedef struct packed {
    logic [TB-1:0] tick;
    logic [31:0]   price;
    logic [43:0]   qty;
    logic [19:0]   cnt;
  } lvl_t;

  typedef struct packed {
    logic [3:0]      n;
    lvl_t [DMAX-1:0] e;      // best first; entries >= n are zero
  } side_t;

  typedef struct packed {
    side_t bid;
    side_t ask;
  } cache_t;

  typedef struct packed {
    logic            valid;
    logic [16:0]     sec;
    logic [2:0]      tab;
    logic [CH_W-1:0] ch;
  } slot_t;

  typedef enum logic [5:0] {
    S_INIT, S_IDLE, S_SEC, S_TRD, S_LOOK, S_LOOK2, S_LOOK3, S_LOOK4, S_DEC, S_INS,
    S_KICK, S_KH, S_KRD, S_KG, S_KG2, S_KCHK, S_KACT,
    S_LVL2, S_LVL3, S_LVL4, S_CA1, S_CA2,
    S_RFS, S_RF0, S_RF1, S_RF2, S_RF3, S_RF4, S_RFW, S_RFW2, S_RFW3, S_RFW4, S_RFL, S_RFL2, S_RFL3,
    S_PUB, S_MB1, S_MB2, S_MB3
  } state_t;

  typedef enum logic [1:0] { MB_STALE, MB_CLEAR, MB_FORCE } mb_mode_t;

  // cache update (S_CA1 -> S_CA2): where each entry of the side comes from
  typedef enum logic [2:0] { C_KEEP, C_NEXT, C_PREV, C_NEW, C_UPD, C_ZERO } csel_t;

  logic              quiet [NCHAN];

  // ---------------------------------------------------------------- hashing (hwmodel key_hash, h1, h2)
  function automatic logic [63:0] kh_id(input logic [63:0] id);
    logic [63:0] h;
    h = '0;
    for (int j = 0; j < 8; j++) h = h ^ KEY_HASH_T[j][id[8*j +: 8]];
    return h;
  endfunction
  function automatic logic [63:0] kh_book(input logic [SLOT_W-1:0] s, input logic odd);
    logic [15:0] b;
    b = 16'({s, odd});
    return KEY_HASH_T[8][b[7:0]] ^ KEY_HASH_T[9][b[15:8]];
  endfunction

  function automatic ent_t way(input logic [4*EW-1:0] bkt, input logic [1:0] w);
    case (w)
      2'd0:    return ent_t'(bkt[0 +: EW]);
      2'd1:    return ent_t'(bkt[EW +: EW]);
      2'd2:    return ent_t'(bkt[2*EW +: EW]);
      default: return ent_t'(bkt[3*EW +: EW]);
    endcase
  endfunction
  function automatic logic [4*EW-1:0] put_way(input logic [4*EW-1:0] bkt, input logic [1:0] w, input ent_t x);
    logic [4*EW-1:0] r;
    for (int i = 0; i < 4; i++) r[EW*i +: EW] = w == 2'(i) ? x : bkt[EW*i +: EW];
    return r;
  endfunction
  // lowest way not live
  function automatic logic [1:0] first_free(input logic [3:0] lv);
    logic [1:0] r;
    r = '0;
    for (int w = 3; w >= 0; w--)
      if (!lv[w]) r = 2'(w);
    return r;
  endfunction
  function automatic logic [2:0] count4(input logic [3:0] v);
    return {2'd0, v[0]} + {2'd0, v[1]} + {2'd0, v[2]} + {2'd0, v[3]};
  endfunction

  function automatic logic better(input logic is_bid, input logic [TB-1:0] a, input logic [TB-1:0] b);
    return is_bid ? (a > b) : (a < b);
  endfunction

  // lowest set bit of v as a one-hot vector
  function automatic logic [NSTASH-1:0] low1_st(input logic [NSTASH-1:0] v);
    return v & (~v + 1'b1);
  endfunction

  // refill search: the best set bit (bids: highest index, asks: lowest), as a
  // one-hot vector (lowest set bit of v, or of v reversed for bids, isolated
  // with a carry chain), then its index
  function automatic logic [63:0] iso64(input logic [63:0] v, input logic bid);
    logic [63:0] r, l, oh;
    for (int i = 0; i < 64; i++) r[i] = bid ? v[63 - i] : v[i];
    l = r & (~r + 64'd1);
    for (int i = 0; i < 64; i++) oh[i] = bid ? l[63 - i] : l[i];
    return oh;
  endfunction
  function automatic logic [5:0] enc64(input logic [63:0] oh);
    logic [5:0] idx;
    idx = '0;
    for (int i = 0; i < 64; i++)
      if (oh[i]) idx = idx | 6'(i);
    return idx;
  endfunction
  function automatic logic [GW-1:0] iso_g(input logic [GW-1:0] v, input logic bid);
    logic [GW-1:0] r, l, oh;
    for (int i = 0; i < GW; i++) r[i] = bid ? v[GW - 1 - i] : v[i];
    l = r & (~r + 1'b1);
    for (int i = 0; i < GW; i++) oh[i] = bid ? l[GW - 1 - i] : l[i];
    return oh;
  endfunction
  function automatic logic [$clog2(GW)-1:0] enc_g(input logic [GW-1:0] oh);
    logic [$clog2(GW)-1:0] idx;
    idx = '0;
    for (int i = 0; i < GW; i++)
      if (oh[i]) idx = idx | ($clog2(GW))'(i);
    return idx;
  endfunction

  // ---------------------------------------------------------------- configuration state
  logic              band_valid [8][16];
  logic [31:0]       band_lo    [8][16];
  logic [31:0]       band_upper [8][16];
  logic [31:0]       band_step  [8][16];
  logic [31:0]       band_base  [8][16];
  logic [32:0]       band_recip [8][16];

  // ---------------------------------------------------------------- memories
  logic [BK_W-1:0]   sec_mem [1 << 17];   // {valid, slot}
  logic [BK_W-1:0]   sec_p, sec_rd;   // two-cycle read (a 2^17-deep RAM is a cascade)
  slot_t             slot_mem [NSLOT];
  slot_t             slot_rd;
  logic [GEN_W-1:0]  slot_gen [NSLOT];    // generation per slot (read ports: ev_gen, wg[0..7])
  logic [GEN_W-1:0]  ev_gen;
  logic [GEN_W-1:0]  wg [8];              // generations of the slots of the 8 ways being read
  logic [4*EW-1:0]   tab0_rd, tab1_rd;    // order_table read data
  cache_t            cache_mem [NBOOK];
  cache_t            cache_rd;
  logic              stale_mem [NBOOK];
  logic              stale_rd;
  logic [63:0]       lad_mem [1 << (BS_W + TB)];
  logic [63:0]       lad_rd;
  logic [63:0]       l0_mem [1 << (BS_W + WI_W)];
  logic [63:0]       l0_rd;
  logic [L1W-1:0]    l1_mem [1 << BS_W];
  logic [L1W-1:0]    l1_rd;

  // stash (st_live: valid and of its slot's current generation)
  ent_t              st_e  [NSTASH];
  logic [NSTASH-1:0] st_live;
  logic [BB_MAX-1:0] st_h1 [NSTASH];
  logic [BB_MAX-1:0] st_h2 [NSTASH];

  // ---------------------------------------------------------------- event / work registers
  state_t            state;
  logic [17:0]       init_i;
  logic [3:0]        e_op;
  logic [CH_W-1:0]   e_ch;
  logic [31:0]       e_seq, e_price, e_qty;
  logic              e_sec_bad;  // SecurityCode >= 2^17: never subscribed
  logic              sec_ok;     // subscribed (S_SEC -> S_TRD)
  logic              e_add, e_mod, e_mkt, e_offer, e_del;  // Add (any lot), Modify, Price = 0, Side = 1,
                                                          // Modify to 0 / Delete
  logic [63:0]       e_id, e_ts;
  logic [63:0]       e_hid;      // key hash of the OrderId bytes
  logic              e_odd;
  logic [BB_MAX-1:0] e_b0, e_b1;
  logic [BB_MAX-1:0] bmask;
  localparam int LW = $clog2(TBL_LAT + 1);
  logic [LW-1:0]     rd_wait;    // S_TRD / S_KRD: cycles of the order table read
  logic [SLOT_W-1:0] slot;
  logic [2:0]        tab;
  logic [CH_W-1:0]   s_ch;
  logic [16:0]       s_sec;
  logic [GEN_W-1:0]  e_gen;
  cache_t            cur_c;
  logic              chg;        // the event changed the book's cache
  logic              stale_old, stale_new;
  // lookup (S_LOOK .. S_LOOK3)
  logic [4*EW-1:0]   bk0, bk1;   // the event's buckets as read
  logic [7:0]        mk;         // way key matches (any generation)
  logic [NSTASH-1:0] ms;         // live stash key matches
  logic [NSTASH-1:0] dv0, dv1;   // live stash entries whose bucket in table 1 / 2 is the event's
  logic [23:0]       hv;         // live matches: ways t0w0..t1w3, stash 0..15
  logic [2:0]        occ0_q, occ1_q;
  logic [1:0]        ff0, ff1;
  logic              st_room;
  logic [NSTASH-1:0] st_free_oh;  // lowest free stash entry, one-hot
  logic [NSTASH-1:0] d0oh, d1oh;
  logic              dr0_ok, dr1_ok;
  ent_t              dr0_e, dr1_e;
  logic              hit;
  logic [1:0]        hit_t;      // 0 table 1, 1 table 2, 2 stash
  logic [1:0]        hit_w;
  logic [NSTASH-1:0] hit_soh;    // stash match, one-hot
  ent_t              hit_e;
  // price -> tick (pr_*), tick -> price (pv_*)
  logic [3:0]        pr_cnt;
  logic [15:0]       pr_cmp;
  logic              pr_lo_ok, pr_ok;
  logic [3:0]        pr_b;
  logic [31:0]       pr_x, pr_step, pr_base;
  logic [32:0]       pr_recip;
  /* verilator lint_off UNUSEDSIGNAL */
  logic [64:0]       pr_m1, pr_m2;     // x * recip: bits 63:32 used
  /* verilator lint_on UNUSEDSIGNAL */
  logic [63:0]       pr_b1, pr_b2;
  logic [31:0]       pr_t1, pr_t2;
  logic              pr_good;
  logic [TB-1:0]     pr_tick;
  logic [2:0]        pv_cnt;
  logic [TB-1:0]     pv_tick;
  logic [15:1]       pv_cmp;
  logic [3:0]        pv_b;
  logic [31:0]       pv_d, pv_lo, pv_step, pv_m1, pv_m2, pv_price;
  // level update
  logic              lv_side;
  logic [TB-1:0]     lv_tick;
  logic [43:0]       lv_dq_add, lv_dq_sub;
  logic [19:0]       lv_dc_add, lv_dc_sub;
  logic              lv_go;      // a level update follows the order table work
  logic [L1W-1:0]    lv_oh1;     // one-hot: the tick's L0 word
  logic              lv_wv;      // the tick's L0 word is valid (L1 bit)
  logic              lv_v;       // the level is non-empty
  logic              lv_gone;    // the level is empty after the update
  logic [63:0]       l0_q, lad_q;
  logic [L1W-1:0]    l1_q;
  logic [43:0]       lv_nq;
  logic [19:0]       lv_nc;
  logic [63:0]       lv_wset, lv_wclr;
  // cache update
  side_t             cs_q;
  logic [DMAX-1:0]   ca_eq, ca_bt, ca_same;
  logic              ca_wb, ca_ltd, ca_full;
  csel_t             ca_sel [DMAX];
  logic [3:0]        ca_n;
  logic              ca_refill;
  logic              ca_new;     // a level is inserted (CA2 waits for its price)
  // kicks
  ent_t              kx;         // entry in hand
  logic              kt;         // the table it goes to next
  logic [BB_MAX-1:0] kb;         // its bucket there
  logic [BB_MAX-1:0] kh1, kh2;   // its buckets in both tables
  logic [4*EW-1:0]   kd;         // content of that bucket (S_KICK)
  logic              kfree;
  logic [1:0]        kff;
  logic [4:0]        kn;
  logic [31:0]       kick_ctr;
  // refill
  logic [L1W-1:0]    l1_cur;     // L1 of the side being updated (after the update)
  logic [TB-1:0]     rf_start;
  logic              rf_all;     // cache side empty: search from the best end
  logic              rf_w0v;
  logic [L1W-1:0]    rf_l1m;
  logic [63:0]       rf_w0m, rf_w1q;
  logic [NG-1:0]     rf_gany;
  logic [NG-1:0][GW-1:0] rf_goh;
  logic [$clog2(GW)-1:0] rf_gidx [NG];
  logic [63:0]       rf_w0oh;
  logic              rf_w0f, rf_l1f;
  logic [5:0]        rf_w0i;
  logic [WI_W-1:0]   rf_l1i, rf_word;
  logic [TB-1:0]     rf_tick;
  // book walk
  logic [BK_W-1:0]   mb_book;
  mb_mode_t          mb_mode;
  logic              mb_quiet;   // the channel goes quiet when the walk ends (RECOVERY begin)
  logic [16:0]       mb_sec;
  logic [CH_W-1:0]   mb_ch;
  logic [GEN_W-1:0]  mb_gen;
  logic              pk_next;    // the slot in slot_rd belongs to the walk (registered: for the next book)
  logic              mb_pick;    // the current slot belongs to the walk
  logic              in_wait;    // the input event was already offered last cycle
  logic              sec_late;   // its security table read is one cycle short

  wire [BK_W-1:0] book     = {slot, e_odd};
  wire [3:0]      depth    = cfg_depth;
  wire [3:0]      depth_m1 = cfg_depth - 4'd1;
  wire            pr_ready = pr_cnt == 4'(PR_DONE);
  wire            pv_ready = pv_cnt == 3'(PV_DONE);

  always_comb begin
    cnt_stash_used = '0;
    for (int i = 0; i < NSTASH; i++) cnt_stash_used = cnt_stash_used + {31'd0, st_live[i]};
  end

  assign in_ready = state == S_IDLE && !snap_hold;
  assign idle = state == S_IDLE;

  // ---------------------------------------------------------------- memory ports
  logic                 tab0_we, tab1_we;
  logic [BB_MAX-1:0]    tab0_wa, tab1_wa, tab0_ra, tab1_ra;
  logic [4*EW-1:0]      tab0_wd, tab1_wd;
  logic                 cache_we;
  logic [BK_W-1:0]      cache_wa, cache_ra;
  cache_t               cache_wd;
  logic                 lad_we;
  logic [BS_W+TB-1:0]   lad_wa, lad_ra;
  logic [63:0]          lad_wd;
  logic                 l0_we;
  logic [BS_W+WI_W-1:0] l0_wa, l0_ra;
  logic [63:0]          l0_wd;
  logic                 l1_we;
  logic [BS_W-1:0]      l1_wa;
  logic [L1W-1:0]       l1_wd;
  logic [SLOT_W-1:0]    slot_ra;
  logic [BS_W-1:0]      l1_ra;
  wire  [BS_W-1:0]      lv_bs = {book, lv_side};
  wire  [BK_W-1:0]      mb_book_n = mb_book + 1'b1;

  always_ff @(posedge clk) begin
    if (state == S_INIT) sec_mem[init_i[16:0]] <= '0;
    else if (cfg_sec_we) sec_mem[cfg_sec_addr] <= {cfg_sec_valid, cfg_sec_slot};
    sec_p <= sec_mem[in_sec[16:0]];
    sec_rd <= sec_p;
    slot_rd <= slot_mem[slot_ra];
    ev_gen <= slot_gen[slot_ra];
    for (int k = 0; k < 8; k++) wg[k] <= slot_gen[way(k < 4 ? bk0 : bk1, 2'(k % 4)).slot];
    if (cache_we) cache_mem[cache_wa] <= cache_wd;
    cache_rd <= cache_mem[cache_ra];
    stale_rd <= stale_mem[cache_ra];
    if (lad_we) lad_mem[lad_wa] <= lad_wd;
    lad_rd <= lad_mem[lad_ra];
    if (l0_we) l0_mem[l0_wa] <= l0_wd;
    l0_rd <= l0_mem[l0_ra];
    if (l1_we) l1_mem[l1_wa] <= l1_wd;
    l1_rd <= l1_mem[l1_ra];
  end

  order_table #(.AW(BB_MAX), .DW(4*EW), .LAT(TBL_LAT)) u_tab0 (
    .clk, .we(tab0_we), .wa(tab0_wa), .wd(tab0_wd), .ra(tab0_ra), .rd(tab0_rd));
  order_table #(.AW(BB_MAX), .DW(4*EW), .LAT(TBL_LAT)) u_tab1 (
    .clk, .we(tab1_we), .wa(tab1_wa), .wd(tab1_wd), .ra(tab1_ra), .rd(tab1_rd));

  // read addresses, by state
  wire in_odd = in_op == OP_ADD_ODD || in_op == OP_DELETE_ODD;
  always_comb begin
    tab0_ra = e_b0;
    tab1_ra = e_b1;
    cache_ra = {slot, e_odd};
    lad_ra = {lv_bs, lv_tick};
    l0_ra = {lv_bs, lv_tick[TB-1:6]};
    l1_ra = lv_bs;
    slot_ra = '0;                    // S_IDLE: slot 0 for a book walk
    case (state)
      S_DEC: begin                   // Modify / Delete: the level of the order found
        lad_ra = {book, hit_e.side, hit_e.tick};
        l0_ra = {book, hit_e.side, hit_e.tick[TB-1:6]};
        l1_ra = {book, hit_e.side};
      end
      S_SEC: slot_ra = sec_rd[SLOT_W-1:0];
      S_KRD: begin
        tab0_ra = kb;
        tab1_ra = kb;
      end
      S_MB1: begin
        cache_ra = mb_book;
        slot_ra = mb_book[BK_W-1:1] + 1'b1;
      end
      S_MB2, S_MB3: begin
        cache_ra = mb_book;                  // held while snap_hold stops the walk in MB2
        slot_ra = mb_book[BK_W-1:1] + 1'b1;  // the next slot (its first book is decided a cycle ahead)
      end
      S_RF0: l0_ra = {lv_bs, rf_start[TB-1:6]};
      S_RFW: l0_ra = {lv_bs, rf_word};
      S_RFL, S_RFL2: lad_ra = {lv_bs, rf_tick};
      default: ;
    endcase
  end

  // ---------------------------------------------------------------- price -> tick (hwmodel HwSpread::tick_of)
  // Starts when the slot's spread table is known (S_TRD); free running, the
  // inputs are the event's and stay put. pr_good / pr_tick are valid once
  // pr_cnt reaches PR_DONE: band compare, band index, band fields, x * recip
  // (2 stages), q * step (2 stages), grid check.
  always_ff @(posedge clk) begin
    for (int b = 0; b < 16; b++)
      pr_cmp[b] <= band_valid[tab][b] && $signed(e_price) <= $signed(band_upper[tab][b]);
    pr_lo_ok <= band_valid[tab][0] && $signed(e_price) >= $signed(band_lo[tab][0]);
    pr_b <= '0;
    for (int b = 15; b >= 0; b--)
      if (pr_cmp[b]) pr_b <= 4'(b);
    pr_ok <= pr_cmp != '0 && pr_lo_ok;
    pr_x <= e_price - band_lo[tab][pr_b];
    pr_step <= band_step[tab][pr_b];
    pr_base <= band_base[tab][pr_b];
    pr_recip <= band_recip[tab][pr_b];
    pr_m1 <= {33'd0, pr_x} * {32'd0, pr_recip};
    pr_m2 <= pr_m1;
    pr_b1 <= {32'd0, pr_m2[63:32]} * {32'd0, pr_step};
    pr_t1 <= pr_base + pr_m2[63:32];
    pr_b2 <= pr_b1;
    pr_t2 <= pr_t1;
    pr_good <= pr_ok && pr_b2 == {32'd0, pr_x} && pr_t2 < (32'd1 << TB);
    pr_tick <= pr_t2[TB-1:0];
  end

  // ---------------------------------------------------------------- tick -> price (hwmodel HwSpread::price_of)
  // Largest band k >= 1 whose base is below the tick, else band 0; started
  // with pv_tick, valid once pv_cnt reaches PV_DONE.
  always_ff @(posedge clk) begin
    for (int k = 1; k < 16; k++)
      pv_cmp[k] <= band_valid[tab][k] && band_base[tab][k] < {{(32-TB){1'b0}}, pv_tick};
    pv_b <= '0;
    for (int k = 1; k < 16; k++)
      if (pv_cmp[k]) pv_b <= 4'(k);
    pv_d <= {{(32-TB){1'b0}}, pv_tick} - band_base[tab][pv_b];
    pv_lo <= band_lo[tab][pv_b];
    pv_step <= band_step[tab][pv_b];
    pv_m1 <= pv_d * pv_step;
    pv_m2 <= pv_m1;
    pv_price <= pv_lo + pv_m2;
  end

  /* verilator lint_off UNUSEDSIGNAL */
  // ---------------------------------------------------------------- lookup helpers
  // S_LOOK3: liveness of the ways read (generation of the entry's slot)
  logic [7:0] wlive;
  always_comb
    for (int k = 0; k < 8; k++) begin
      ent_t x;
      x = way(k < 4 ? bk0 : bk1, 2'(k % 4));
      wlive[k] = x.valid && x.gen == wg[k];
    end
  // S_KCHK: liveness of the kick bucket's ways (in bk0 / bk1, by kt)
  wire [4*EW-1:0] kr = kt ? bk1 : bk0;
  logic [3:0] klive;
  always_comb
    for (int w = 0; w < 4; w++) begin
      ent_t x;
      x = way(kr, 2'(w));
      klive[w] = x.valid && x.gen == wg[{kt, 2'(w)}];
    end

  /* verilator lint_on UNUSEDSIGNAL */

  // ---------------------------------------------------------------- cache update (S_CA1 / S_CA2)
  wire is_bid = !lv_side;
  csel_t ca_sel_c [DMAX];
  logic [3:0] ca_n_c;
  logic ca_refill_c, ca_chg_c, ca_new_c;
  always_comb begin
    logic found, gone, ins, acc;
    logic [DMAX-1:0] ge;   // at or after the found entry
    found = ca_eq != '0;
    gone = lv_gone;
    ins = !found && !gone && (ca_ltd || ca_wb);
    acc = 1'b0;
    for (int i = 0; i < DMAX; i++) begin
      acc = acc || ca_eq[i];
      ge[i] = acc;
    end
    for (int i = 0; i < DMAX; i++) begin
      ca_sel_c[i] = C_KEEP;
      if (found && gone) begin        // level gone: close the gap
        if (i == DMAX - 1) ca_sel_c[i] = C_ZERO;
        else if (ge[i]) ca_sel_c[i] = C_NEXT;
      end else if (found) begin
        if (ca_eq[i]) ca_sel_c[i] = C_UPD;
      end else if (ins) begin         // ca_bt: the entries better than the new level (a prefix)
        if (4'(i) >= depth) ca_sel_c[i] = C_ZERO;
        else if (!ca_bt[i] && (i == 0 || ca_bt[i == 0 ? 0 : i - 1])) ca_sel_c[i] = C_NEW;
        else if (i != 0 && !ca_bt[i == 0 ? 0 : i - 1]) ca_sel_c[i] = C_PREV;
      end
    end
    ca_n_c = found && gone ? cs_q.n - 4'd1 : ins ? (ca_ltd ? cs_q.n + 4'd1 : depth) : cs_q.n;
    // a cached level emptied while the cache was full: deeper levels may exist
    ca_refill_c = found && gone && ca_full;
    // the side changes: a level removed or inserted, or a cached level's quantity / count
    ca_chg_c = (found && gone) || ins || (found && (ca_eq & ~ca_same) != '0);
    ca_new_c = ins;   // the new level's price is needed
  end

  side_t ca_side;
  always_comb begin
    ca_side.n = ca_n;
    for (int i = 0; i < DMAX; i++) begin
      case (ca_sel[i])
        C_NEXT:  ca_side.e[i] = cs_q.e[i == DMAX - 1 ? i : i + 1];
        C_PREV:  ca_side.e[i] = cs_q.e[i == 0 ? 0 : i - 1];
        C_NEW:   ca_side.e[i] = '{tick: lv_tick, price: pv_price, qty: lv_nq, cnt: lv_nc};
        C_UPD:   ca_side.e[i] = '{tick: cs_q.e[i].tick, price: cs_q.e[i].price, qty: lv_nq, cnt: lv_nc};
        C_ZERO:  ca_side.e[i] = '0;
        default: ca_side.e[i] = cs_q.e[i];
      endcase
    end
  end
  side_t cur_side;
  assign cur_side = lv_side ? cur_c.ask : cur_c.bid;

  // ---------------------------------------------------------------- main FSM
  task automatic emit_data(input logic [SLOT_W-1:0] s, input logic odd, input logic [16:0] sec, input cache_t c,
                           input logic st);
    snap_slot <= s;
    snap_odd <= odd;
    snap_sec <= sec;
    snap_ch <= e_ch;
    snap_seq <= e_seq;
    snap_op <= e_op;
    snap_stale <= st;
    snap_ts <= e_ts;
    snap_nb <= c.bid.n;
    snap_na <= c.ask.n;
    for (int i = 0; i < DMAX; i++) begin
      snap_bid_price[32*i +: 32] <= c.bid.e[i].price;
      snap_bid_qty[44*i +: 44] <= c.bid.e[i].qty;
      snap_bid_cnt[20*i +: 20] <= c.bid.e[i].cnt;
      snap_ask_price[32*i +: 32] <= c.ask.e[i].price;
      snap_ask_qty[44*i +: 44] <= c.ask.e[i].qty;
      snap_ask_cnt[20*i +: 20] <= c.ask.e[i].cnt;
    end
  endtask

  task automatic stored();  // an Add stored its order
    cnt_adds <= cnt_adds + 32'd1;
    if (e_mkt) cnt_market_orders <= cnt_market_orders + 32'd1;
    state <= lv_go ? S_LVL2 : S_PUB;   // the level's reads were issued in this state
  endtask

  task automatic mb_next();
    if (mb_book == BK_W'(NBOOK - 1)) begin
      if (mb_quiet) quiet[e_ch] <= 1'b1;
      state <= S_IDLE;
    end else begin
      mb_book <= mb_book_n;
      state <= S_MB1;
    end
  endtask

  // write back the book's cache and stale flag; snapshot if either changed
  task automatic publish(input cache_t c);
    cache_we <= 1'b1;
    cache_wa <= book;
    cache_wd <= c;
    stale_mem[book] <= stale_new;
    emit_data(slot, e_odd, s_sec, c, stale_new);
    snap_valid <= (chg || stale_new != stale_old) && !quiet[s_ch];
    state <= S_IDLE;
  endtask

  task automatic pv_start(input logic [TB-1:0] t);
    pv_tick <= t;
    pv_cnt <= 3'd1;
  endtask

  /* verilator lint_off UNUSEDSIGNAL */  // local hashes / entries: only some bits used
  always_ff @(posedge clk) begin
    tab0_we <= 1'b0;
    tab1_we <= 1'b0;
    cache_we <= 1'b0;
    lad_we <= 1'b0;
    l0_we <= 1'b0;
    l1_we <= 1'b0;
    snap_valid <= 1'b0;
    bmask <= BB_MAX'((32'd1 << cfg_bucket_bits) - 32'd1);
    if (pr_cnt != 4'd0 && !pr_ready) pr_cnt <= pr_cnt + 4'd1;
    if (pv_cnt != 3'd0 && !pv_ready) pv_cnt <= pv_cnt + 3'd1;
    if (e_add && pr_ready && pv_cnt == 3'd0 && state != S_IDLE) pv_start(pr_tick);  // an Add's level price
    in_wait <= in_valid && !in_ready;
    pk_next <= slot_rd.valid && (state == S_IDLE ? in_op == OP_DR || slot_rd.ch == in_ch
                                                 : e_op == OP_DR || slot_rd.ch == e_ch);
    if (rst) begin
      state <= S_INIT;
      init_i <= '0;
      kick_ctr <= '0;
      pr_cnt <= '0;
      pv_cnt <= '0;
      for (int t = 0; t < 8; t++)
        for (int b = 0; b < 16; b++) band_valid[t][b] <= 1'b0;
      st_live <= '0;
      for (int i = 0; i < NSTASH; i++) st_e[i].valid <= 1'b0;
      for (int i = 0; i < NCHAN; i++) quiet[i] <= 1'b0;
      {cnt_unsubscribed, cnt_adds, cnt_modifies, cnt_deletes, cnt_unknown_order, cnt_duplicate_add,
       cnt_side_mismatch, cnt_bad_price, cnt_market_orders, cnt_table_full, cnt_book_clears, cnt_snapshots,
       cnt_stash_high, cnt_kicks, cnt_busy_cycles} <= '0;
    end else begin
      // configuration
      if (state == S_INIT) begin
        if (init_i[17:SLOT_W] == '0) begin
          slot_mem[init_i[SLOT_W-1:0]] <= '0;
          slot_gen[init_i[SLOT_W-1:0]] <= '0;
        end
      end else if (cfg_slot_we) begin
        slot_mem[cfg_slot_idx] <= '{valid: cfg_slot_valid, sec: cfg_slot_sec, tab: cfg_slot_tab, ch: cfg_slot_ch};
      end
      if (cfg_band_we) begin
        band_valid[cfg_band_tab][cfg_band_idx] <= cfg_band_valid;
        band_lo[cfg_band_tab][cfg_band_idx] <= cfg_band_lo;
        band_upper[cfg_band_tab][cfg_band_idx] <= cfg_band_upper;
        band_step[cfg_band_tab][cfg_band_idx] <= cfg_band_step;
        band_base[cfg_band_tab][cfg_band_idx] <= cfg_band_base;
        band_recip[cfg_band_tab][cfg_band_idx] <= cfg_band_recip;
      end
      if (cnt_stash_used > cnt_stash_high) cnt_stash_high <= cnt_stash_used;
      if (state != S_IDLE && state != S_INIT) cnt_busy_cycles <= cnt_busy_cycles + 32'd1;
      if (snap_valid) cnt_snapshots <= cnt_snapshots + 32'd1;

      case (state)
        // ------------------------------------------------------------ zero the memories
        S_INIT: begin
          if (init_i[17:BB_MAX] == '0) begin
            tab0_we <= 1'b1;
            tab0_wa <= init_i[BB_MAX-1:0];
            tab0_wd <= '0;
            tab1_we <= 1'b1;
            tab1_wa <= init_i[BB_MAX-1:0];
            tab1_wd <= '0;
          end
          if (init_i[17:BK_W] == '0) begin
            cache_we <= 1'b1;
            cache_wa <= init_i[BK_W-1:0];
            cache_wd <= '0;
            stale_mem[init_i[BK_W-1:0]] <= 1'b0;
          end
          if (init_i[17:BS_W] == '0) begin
            l1_we <= 1'b1;
            l1_wa <= init_i[BS_W-1:0];
            l1_wd <= '0;
          end
          init_i <= init_i + 18'd1;
          if (init_i == 18'((1 << 17) - 1)) state <= S_IDLE;
        end

        // ------------------------------------------------------------ accept an event
        S_IDLE: begin
          pr_cnt <= '0;
          pv_cnt <= '0;
          if (in_valid && !snap_hold) begin
            e_op <= in_op;
            e_ch <= in_ch;
            e_seq <= in_seq;
            e_sec_bad <= in_sec[31:17] != 15'd0;
            sec_late <= !in_wait;
            e_add <= in_op == OP_ADD || in_op == OP_ADD_ODD;
            e_mod <= in_op == OP_MODIFY;
            e_mkt <= in_price == 32'd0;
            e_offer <= in_side == 16'd1;
            e_del <= in_op != OP_MODIFY || in_qty == 32'd0;
            e_id <= in_id;
            e_hid <= kh_id(in_id);
            e_price <= in_price;
            e_qty <= in_qty;
            e_ts <= in_ts;
            e_odd <= in_odd;
            mb_book <= '0;
            mb_mode <= (in_op == OP_SEQ_RESET || (in_op == OP_DR && in_aux == 32'd1) ||
                        (in_op == OP_RECOVERY && in_aux == REC_CLEAR)) ? MB_CLEAR :
                       (in_op == OP_RECOVERY && in_aux == REC_LIVE) ? MB_FORCE : MB_STALE;
            mb_quiet <= in_op == OP_RECOVERY && in_aux == REC_BEGIN;
            if (in_op == OP_RECOVERY && in_aux == REC_LIVE) quiet[in_ch] <= 1'b0;
            case (in_op)
              OP_ADD, OP_ADD_ODD, OP_MODIFY, OP_DELETE, OP_DELETE_ODD: state <= S_SEC;
              OP_SEQ_RESET, OP_GAP, OP_MALFORMED: state <= S_MB1;
              OP_DR: if (in_aux == 32'd1 || in_aux == 32'd2) state <= S_MB1;
              OP_RECOVERY: if (in_aux == REC_BEGIN || in_aux == REC_CLEAR || in_aux == REC_LIVE) state <= S_MB1;
              default: ;
            endcase
          end
        end

        // ------------------------------------------------------------ security -> slot; bucket hashes; slot read issued
        S_SEC: begin
          logic [63:0] h;
          h = e_hid ^ kh_book(sec_rd[SLOT_W-1:0], e_odd);
          sec_ok <= sec_rd[SLOT_W] && !e_sec_bad;
          slot <= sec_rd[SLOT_W-1:0];
          e_b0 <= h[BB_MAX-1:0] & bmask;
          e_b1 <= h[32 +: BB_MAX] & bmask;
          rd_wait <= '0;
          sec_late <= 1'b0;
          if (!sec_late) state <= S_TRD;   // else the read of a freshly offered event lands next cycle
        end

        // ------------------------------------------------------------ bucket, cache, slot reads in flight; price pipeline
        S_TRD: begin
          if (rd_wait == '0) begin
            tab <= slot_rd.tab;
            s_ch <= slot_rd.ch;
            s_sec <= slot_rd.sec;
            e_gen <= ev_gen;
            pr_cnt <= 4'd1;
          end
          rd_wait <= rd_wait + 1'b1;
          if (rd_wait == '0 && !sec_ok) begin
            cnt_unsubscribed <= cnt_unsubscribed + 32'd1;
            state <= S_IDLE;
          end else if (rd_wait == LW'(TBL_LAT - 1)) begin
            state <= S_LOOK;
          end
        end

        // ------------------------------------------------------------ buckets and cache arrive
        S_LOOK: begin
          cur_c <= cache_rd;
          chg <= 1'b0;
          stale_old <= stale_rd;
          stale_new <= stale_rd;
          bk0 <= tab0_rd;
          bk1 <= tab1_rd;
          for (int i = 0; i < NSTASH; i++) begin
            ms[i] <= st_live[i] && st_e[i].slot == slot && st_e[i].odd == e_odd && st_e[i].id == e_id;
            dv0[i] <= st_live[i] && st_h1[i] == e_b0;
            dv1[i] <= st_live[i] && st_h2[i] == e_b1;
          end
          state <= S_LOOK2;
        end

        // ------------------------------------------------------------ key compare; way generations read
        S_LOOK2: begin
          for (int k = 0; k < 8; k++) begin
            ent_t x;
            x = way(k < 4 ? bk0 : bk1, 2'(k % 4));
            mk[k] <= x.valid && x.slot == slot && x.odd == e_odd && x.id == e_id;
          end
          state <= S_LOOK3;
        end

        // ------------------------------------------------------------ way generations: live, matches, free ways
        S_LOOK3: begin
          hv <= {ms, mk & wlive};
          occ0_q <= count4(wlive[3:0]);
          occ1_q <= count4(wlive[7:4]);
          ff0 <= first_free(wlive[3:0]);
          ff1 <= first_free(wlive[7:4]);
          st_room <= st_live != '1;
          st_free_oh <= low1_st(~st_live);
          d0oh <= low1_st(dv0);
          d1oh <= low1_st(dv1);
          dr0_ok <= dv0 != '0;
          dr1_ok <= dv1 != '0;
          state <= S_LOOK4;
        end

        // ------------------------------------------------------------ the match (first in table, way, stash order); drain candidates
        S_LOOK4: begin
          logic [23:0] oh;
          ent_t e, d0, d1;
          oh = hv & (~hv + 24'd1);
          e = '0;
          for (int k = 0; k < 8; k++)
            if (oh[k]) e = e | way(k < 4 ? bk0 : bk1, 2'(k % 4));
          for (int i = 0; i < NSTASH; i++)
            if (oh[8 + i]) e = e | st_e[i];
          d0 = '0;
          d1 = '0;
          for (int i = 0; i < NSTASH; i++) begin
            if (d0oh[i]) d0 = d0 | st_e[i];
            if (d1oh[i]) d1 = d1 | st_e[i];
          end
          hit <= hv != '0;
          hit_t <= oh[3:0] != '0 ? 2'd0 : oh[7:4] != '0 ? 2'd1 : 2'd2;
          hit_w <= {oh[2] | oh[3] | oh[6] | oh[7], oh[1] | oh[3] | oh[5] | oh[7]};
          hit_soh <= oh[23:8];
          hit_e <= e;
          dr0_e <= d0;
          dr1_e <= d1;
          state <= S_DEC;
        end

        // ------------------------------------------------------------ decide
        S_DEC: begin
          if (e_add) begin
            if (pr_ready) begin
              state <= S_PUB;
              if (hit) begin
                cnt_duplicate_add <= cnt_duplicate_add + 32'd1;
                stale_new <= 1'b1;
              end else if (!e_mkt && !pr_good) begin
                cnt_bad_price <= cnt_bad_price + 32'd1;
                stale_new <= 1'b1;
              end else begin
                kx <= '{valid: 1'b1, odd: e_odd, id: e_id, slot: slot, side: e_offer,
                        market: e_mkt, tick: e_mkt ? '0 : pr_tick, qty: e_qty, gen: e_gen};
                lv_side <= e_offer;
                lv_tick <= pr_tick;
                lv_dq_add <= {12'd0, e_qty};
                lv_dq_sub <= '0;
                lv_dc_add <= 20'd1;
                lv_dc_sub <= '0;
                lv_go <= !e_mkt;
                state <= S_INS;
              end
            end
          end else if (!hit) begin  // MODIFY / DELETE / DELETE_ODD
            cnt_unknown_order <= cnt_unknown_order + 32'd1;
            stale_new <= 1'b1;
            state <= S_PUB;
          end else begin
            logic del;
            ent_t ne;
            if (hit_e.side != e_offer) cnt_side_mismatch <= cnt_side_mismatch + 32'd1;
            if (e_mod) cnt_modifies <= cnt_modifies + 32'd1;
            else cnt_deletes <= cnt_deletes + 32'd1;
            del = e_del;
            lv_side <= hit_e.side;
            lv_tick <= hit_e.tick;
            lv_dq_add <= del ? 44'd0 : {12'd0, e_qty};
            lv_dq_sub <= {12'd0, hit_e.qty};
            lv_dc_add <= '0;
            lv_dc_sub <= del ? 20'd1 : 20'd0;
            pv_start(hit_e.tick);
            ne = hit_e;
            ne.qty = e_qty;
            ne.valid = !del;
            if (hit_t == 2'd2) begin
              for (int i = 0; i < NSTASH; i++)
                if (hit_soh[i]) begin
                  st_e[i] <= ne;
                  st_live[i] <= !del;
                end
            end else begin
              // a freed way takes the lowest live stash entry whose bucket it is
              if (del && (hit_t[0] ? dr1_ok : dr0_ok)) begin
                ne = hit_t[0] ? dr1_e : dr0_e;
                for (int i = 0; i < NSTASH; i++)
                  if (hit_t[0] ? d1oh[i] : d0oh[i]) begin
                    st_e[i].valid <= 1'b0;
                    st_live[i] <= 1'b0;
                  end
              end
              if (hit_t[0]) begin
                tab1_we <= 1'b1;
                tab1_wa <= e_b1;
                tab1_wd <= put_way(bk1, hit_w, ne);
              end else begin
                tab0_we <= 1'b1;
                tab0_wa <= e_b0;
                tab0_wd <= put_way(bk0, hit_w, ne);
              end
            end
            state <= hit_e.market ? S_PUB : S_LVL2;   // the level's reads were issued in this state
          end
        end

        // ------------------------------------------------------------ store an order
        S_INS: begin
          if (occ0_q != 3'd4 || occ1_q != 3'd4) begin
            if (occ1_q < occ0_q) begin
              tab1_we <= 1'b1;
              tab1_wa <= e_b1;
              tab1_wd <= put_way(bk1, ff1, kx);
            end else begin
              tab0_we <= 1'b1;
              tab0_wa <= e_b0;
              tab0_wd <= put_way(bk0, ff0, kx);
            end
            stored();
          end else if (st_room) begin  // cuckoo kicks, starting in table 1
            kt <= 1'b0;
            kb <= e_b0;
            kd <= bk0;
            kn <= '0;
            state <= S_KICK;
          end else begin
            cnt_table_full <= cnt_table_full + 32'd1;
            stale_new <= 1'b1;
            state <= S_PUB;
          end
        end

        S_KICK: begin  // place kx in way (kick_ctr mod 4), take the evicted entry
          if (kt) begin
            tab1_we <= 1'b1;
            tab1_wa <= kb;
            tab1_wd <= put_way(kd, kick_ctr[1:0], kx);
          end else begin
            tab0_we <= 1'b1;
            tab0_wa <= kb;
            tab0_wd <= put_way(kd, kick_ctr[1:0], kx);
          end
          kx <= way(kd, kick_ctr[1:0]);
          kt <= !kt;
          kick_ctr <= kick_ctr + 32'd1;
          cnt_kicks <= cnt_kicks + 32'd1;
          kn <= kn + 5'd1;
          state <= S_KH;
        end

        S_KH: begin  // the evicted entry's buckets
          logic [63:0] h;
          logic [BB_MAX-1:0] h1, h2;
          h = kh_id(kx.id) ^ kh_book(kx.slot, kx.odd);
          h1 = h[BB_MAX-1:0] & bmask;
          h2 = h[32 +: BB_MAX] & bmask;
          kh1 <= h1;
          kh2 <= h2;
          kb <= kt ? h2 : h1;
          rd_wait <= '0;
          state <= S_KRD;
        end

        S_KRD: begin  // its bucket in the other table is being read
          rd_wait <= rd_wait + 1'b1;
          if (rd_wait == LW'(TBL_LAT - 1)) state <= S_KG;
        end

        S_KG: begin   // bucket arrives (into bk0 / bk1: the event's buckets are no longer needed)
          if (kt) bk1 <= tab1_rd;
          else bk0 <= tab0_rd;
          state <= S_KG2;
        end

        S_KG2: state <= S_KCHK;   // generations of its ways being read

        S_KCHK: begin
          kfree <= klive != 4'hF;
          kff <= first_free(klive);
          state <= S_KACT;
        end

        S_KACT: begin
          kd <= kr;
          if (kfree) begin
            if (kt) begin
              tab1_we <= 1'b1;
              tab1_wa <= kb;
              tab1_wd <= put_way(kr, kff, kx);
            end else begin
              tab0_we <= 1'b1;
              tab0_wa <= kb;
              tab0_wd <= put_way(kr, kff, kx);
            end
            stored();
          end else if (kn == 5'(MAXKICK)) begin
            for (int i = 0; i < NSTASH; i++)
              if (st_free_oh[i]) begin
                st_e[i] <= kx;
                st_live[i] <= 1'b1;
                st_h1[i] <= kh1;
                st_h2[i] <= kh2;
              end
            stored();
          end else begin
            state <= S_KICK;
          end
        end

        // ------------------------------------------------------------ level update
        S_LVL2: begin  // ladder, L0, L1 words of the level arrive
          for (int i = 0; i < L1W; i++) lv_oh1[i] <= lv_tick[TB-1:6] == WI_W'(i);
          lv_wv <= l1_rd[lv_tick[TB-1:6]];
          lv_v <= l1_rd[lv_tick[TB-1:6]] && l0_rd[lv_tick[5:0]];
          l0_q <= l0_rd;
          lad_q <= lad_rd;
          l1_q <= l1_rd;
          state <= S_LVL3;
        end

        S_LVL3: begin
          logic [63:0] w, bit1;
          w = lv_wv ? l0_q : 64'd0;
          bit1 = 64'd1 << lv_tick[5:0];
          lv_nq <= (lv_v ? lad_q[63:20] : 44'd0) + lv_dq_add - lv_dq_sub;
          lv_nc <= (lv_v ? lad_q[19:0] : 20'd0) + lv_dc_add - lv_dc_sub;
          lv_wset <= w | bit1;
          lv_wclr <= w & ~bit1;
          state <= S_LVL4;
        end

        S_LVL4: begin
          logic [L1W-1:0] nl1;
          logic nz;
          logic [TB-1:0] worst;
          nz = lv_nc != 20'd0;
          lv_gone <= !nz;
          for (int i = 0; i < L1W; i++) nl1[i] = lv_oh1[i] ? (nz || lv_wclr != 64'd0) : l1_q[i];
          lad_we <= 1'b1;
          lad_wa <= {lv_bs, lv_tick};
          lad_wd <= {lv_nq, lv_nc};
          l0_we <= 1'b1;
          l0_wa <= {lv_bs, lv_tick[TB-1:6]};
          l0_wd <= nz ? lv_wset : lv_wclr;
          l1_we <= 1'b1;
          l1_wa <= lv_bs;
          l1_wd <= nl1;
          l1_cur <= nl1;
          // cache update, first step: compare the level with the cached side
          worst = cur_side.e[depth_m1].tick;
          cs_q <= cur_side;
          for (int i = 0; i < DMAX; i++) begin
            ca_eq[i] <= 4'(i) < cur_side.n && cur_side.e[i].tick == lv_tick;
            ca_bt[i] <= 4'(i) < cur_side.n && better(is_bid, cur_side.e[i].tick, lv_tick);
            ca_same[i] <= cur_side.e[i].qty == lv_nq && cur_side.e[i].cnt == lv_nc;
          end
          ca_wb <= better(is_bid, lv_tick, worst);
          ca_ltd <= cur_side.n < depth;
          ca_full <= cur_side.n == depth;
          state <= S_CA1;
        end

        // ------------------------------------------------------------ cache update
        S_CA1: begin  // remove / update / insert: entry sources
          for (int i = 0; i < DMAX; i++) ca_sel[i] <= ca_sel_c[i];
          ca_n <= ca_n_c;
          ca_refill <= ca_refill_c;
          chg <= ca_chg_c;
          ca_new <= ca_new_c;
          state <= S_CA2;
        end

        S_CA2: begin  // move the entries; publish unless a refill follows
          if (pv_ready || !ca_new) begin
            cache_t c;
            c = cur_c;
            if (lv_side) c.ask = ca_side;
            else c.bid = ca_side;
            cur_c <= c;
            if (ca_refill) state <= S_RFS;
            else publish(c);
          end
        end

        // ------------------------------------------------------------ refill: best level worse than the cache
        S_RFS: begin
          rf_all <= cur_side.n == 4'd0;
          rf_start <= cur_side.n == 4'd0 ? '0 : cur_side.e[4'(cur_side.n - 4'd1)].tick;
          state <= S_RF0;
        end

        S_RF0: begin  // L0 word of the cache's worst tick in flight; L1 bits worse than it
          for (int i = 0; i < L1W; i++)
            rf_l1m[i] <= l1_cur[i] && (rf_all || (is_bid ? WI_W'(i) < rf_start[TB-1:6] : WI_W'(i) > rf_start[TB-1:6]));
          rf_w0v <= l1_cur[rf_start[TB-1:6]];
          state <= S_RF1;
        end

        S_RF1: begin
          for (int i = 0; i < 64; i++)
            rf_w0m[i] <= rf_w0v && l0_rd[i] && (is_bid ? 6'(i) < rf_start[5:0] : 6'(i) > rf_start[5:0]);
          for (int g = 0; g < NG; g++) begin
            rf_gany[g] <= rf_l1m[g*GW +: GW] != '0;
            rf_goh[g] <= iso_g(rf_l1m[g*GW +: GW], is_bid);
          end
          state <= S_RF2;
        end

        S_RF2: begin
          rf_w0f <= rf_w0m != 64'd0;
          rf_w0oh <= iso64(rf_w0m, is_bid);
          for (int g = 0; g < NG; g++) rf_gidx[g] <= enc_g(rf_goh[g]);
          state <= S_RF3;
        end

        S_RF3: begin
          logic [WI_W-1:0] li;
          rf_w0i <= enc64(rf_w0oh);
          li = '0;
          if (is_bid) begin
            for (int g = 0; g < NG; g++)
              if (rf_gany[g]) li = WI_W'(g * GW) + WI_W'(rf_gidx[g]);
          end else begin
            for (int g = NG - 1; g >= 0; g--)
              if (rf_gany[g]) li = WI_W'(g * GW) + WI_W'(rf_gidx[g]);
          end
          rf_l1f <= rf_gany != '0;
          rf_l1i <= li;
          state <= S_RF4;
        end

        S_RF4: begin
          if (!rf_all && rf_w0f) begin
            rf_tick <= {rf_start[TB-1:6], rf_w0i};
            pv_start({rf_start[TB-1:6], rf_w0i});
            state <= S_RFL;
          end else if (rf_l1f) begin
            rf_word <= rf_l1i;
            state <= S_RFW;
          end else begin
            state <= S_PUB;   // no deeper level
          end
        end

        S_RFW: state <= S_RFW2;   // that L0 word in flight

        S_RFW2: begin
          rf_w1q <= l0_rd;
          state <= S_RFW3;
        end

        S_RFW3: begin
          rf_w1q <= iso64(rf_w1q, is_bid);
          state <= S_RFW4;
        end

        S_RFW4: begin
          rf_tick <= {rf_word, enc64(rf_w1q)};
          pv_start({rf_word, enc64(rf_w1q)});
          state <= S_RFL;
        end

        S_RFL: state <= S_RFL2;   // ladder entry in flight

        S_RFL2: begin
          lad_q <= lad_rd;
          state <= S_RFL3;
        end

        S_RFL3: begin
          if (pv_ready) begin
            if (lv_side) begin
              cur_c.ask.e[cur_c.ask.n] <= '{tick: rf_tick, price: pv_price, qty: lad_q[63:20], cnt: lad_q[19:0]};
              cur_c.ask.n <= cur_c.ask.n + 4'd1;
            end else begin
              cur_c.bid.e[cur_c.bid.n] <= '{tick: rf_tick, price: pv_price, qty: lad_q[63:20], cnt: lad_q[19:0]};
              cur_c.bid.n <= cur_c.bid.n + 4'd1;
            end
            chg <= 1'b1;
            state <= S_PUB;
          end
        end

        // ------------------------------------------------------------ write back, publish
        S_PUB: publish(cur_c);

        // ------------------------------------------------------------ walk the books: clear or mark stale
        S_MB1: begin  // the book's cache read in flight
          if (!mb_book[0]) begin  // first book of a slot: its slot entry is in slot_rd, pk_next says if it is walked
            mb_pick <= pk_next;
            mb_sec <= slot_rd.sec;
            mb_ch <= slot_rd.ch;
            mb_gen <= ev_gen;
          end
          if (mb_book[0] ? mb_pick : pk_next) state <= S_MB2;
          else mb_next();
        end

        S_MB2: if (!snap_hold) begin
          if (mb_mode == MB_FORCE) begin  // RECOVERY live: publish as is
            emit_data(mb_book[BK_W-1:1], mb_book[0], mb_sec, cache_rd, stale_rd);
            snap_valid <= 1'b1;
            mb_next();
          end else if (mb_mode == MB_CLEAR) begin
            if (!mb_book[0]) begin  // the slot's orders are gone
              logic [GEN_W-1:0] g;
              g = mb_gen + 1'b1;
              slot_gen[mb_book[BK_W-1:1]] <= g;
              for (int i = 0; i < NSTASH; i++)
                if (st_e[i].slot == mb_book[BK_W-1:1]) st_live[i] <= st_e[i].valid && st_e[i].gen == g;
            end
            cache_we <= 1'b1;
            cache_wa <= mb_book;
            cache_wd <= '0;
            stale_mem[mb_book] <= 1'b0;
            l1_we <= 1'b1;
            l1_wa <= {mb_book, 1'b0};
            l1_wd <= '0;
            cnt_book_clears <= cnt_book_clears + 32'd1;
            emit_data(mb_book[BK_W-1:1], mb_book[0], mb_sec, '0, 1'b0);
            snap_valid <= (cache_rd.bid.n != 4'd0 || cache_rd.ask.n != 4'd0 || stale_rd) && !quiet[mb_ch];
            state <= S_MB3;
          end else begin
            stale_mem[mb_book] <= 1'b1;
            emit_data(mb_book[BK_W-1:1], mb_book[0], mb_sec, cache_rd, 1'b1);
            snap_valid <= !stale_rd && !quiet[mb_ch];
            mb_next();
          end
        end

        S_MB3: begin
          l1_we <= 1'b1;
          l1_wa <= {mb_book, 1'b1};
          l1_wd <= '0;
          mb_next();
        end

        default: state <= S_IDLE;
      endcase
    end
  end

  /* verilator lint_on UNUSEDSIGNAL */

endmodule
