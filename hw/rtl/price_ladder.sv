// External price ladder (plan §4.8): the full price-level ladder of every
// book side in external memory (HBM / DDR behind an AXI4 port), so the book
// count is no longer limited by on-chip RAM. The book engine keeps the top
// levels in its cache and sends this module, in order:
//   UPDATE (book side, tick, +dq, +dc)  every level change (fire and forget);
//          with cmd_abs the new value itself (the engine knows it when the
//          level is in its cache or better than the cache's worst): the
//          ladder entry is then written without being read
//   QUERY  (book side, start tick)      best non-empty level strictly worse
//                                        than start (or the best of the side),
//                                        answered on rsp_* (the refill)
//   CLEAR  (book)                        both sides of a book empty
// Commands are executed one at a time in arrival order, so a query sees every
// update sent before it.
//
// Storage, per book side bs = {slot, odd, side} (side 1 = asks):
//   ladder  external, word {bs, tick}: {qty[63:20], count[19:0]}
//   L0      external, word 2^(BS_W+TB) + {bs, tick / 64}: level non-empty bits
//   L1      on chip, row bs: L0 word non-zero bits (2^(TB-6) bits)
// A word counts only behind a set bit one level up: L0 word w is zero while
// L1 bit w is 0, a ladder entry is empty while its L0 bit is 0. So CLEAR only
// zeroes two L1 rows (lazy clear), memory needs no initialization, and an
// update of an empty level or word writes it without reading it first.
//
// Word cache: NC fully associative entries of one 64-bit memory word each,
// write-through (every changed word is written at once, at most MAXW writes
// outstanding). An entry with writes outstanding is not replaced, so a word
// read from memory is never older than the last write of it, and reads are
// only issued for words not in the cache. Stale entries (a cleared book's
// words) are harmless: they are read only behind a set bit, which a CLEAR
// removed, and overwritten when the bit is set again. Replacement: a
// round-robin pointer, skipping entries with writes outstanding and the
// entry the command holds. One read outstanding at a time (the command waits
// for it): an update that hits costs about 8 cycles, each miss one memory
// round trip (an update needs at most two: L0 word, then the ladder entry;
// an absolute update at most one, the L0 word).
//
// AXI4 master, 64-bit data, single-beat INCR transfers, one ID (responses in
// order). cfg_base: byte address of the region, 8-byte aligned; set before
// the first command (the region is 2^(BS_W+TB) * 8 bytes plus 1/64 of that).
// After reset the L1 rows are zeroed (2^BS_W cycles, ready low).

module price_ladder #(
  parameter int BS_W = 7,     // book side bits: {slot, odd, side}
  parameter int TB   = 15,    // tick bits (>= 7)
  parameter int NC   = 16,    // word cache entries
  parameter int QAW  = 4,     // command FIFO: 2^QAW entries
  parameter int MAXW = 8      // writes outstanding at most (< NC - 1)
) (
  input  logic              clk,
  input  logic              rst,
  input  logic [63:0]       cfg_base,
  // commands
  input  logic              cmd_valid,
  output logic              cmd_ready,     // from registers only
  input  logic [1:0]        cmd_op,        // LAD_UPDATE / LAD_QUERY / LAD_CLEAR
  input  logic [BS_W-1:0]   cmd_bs,        // CLEAR: the book is cmd_bs[BS_W-1:1]
  input  logic [TB-1:0]     cmd_tick,
  input  logic              cmd_all,       // QUERY: the best level of the side (cmd_tick ignored)
  input  logic [43:0]       cmd_dq,        // UPDATE: quantity delta mod 2^44
  input  logic [19:0]       cmd_dc,        // UPDATE: count delta mod 2^20
  input  logic              cmd_abs,       // UPDATE: cmd_dq / cmd_dc are the new qty / count
  // query answers (one-cycle pulse)
  output logic              rsp_valid,
  output logic              rsp_found,
  output logic [TB-1:0]     rsp_tick,
  output logic [43:0]       rsp_qty,
  output logic [19:0]       rsp_cnt,
  output logic              ready,         // L1 zeroed after reset
  output logic              idle,          // ready, no command queued or running, no write outstanding
  // AXI4 master
  output logic [63:0]       m_araddr,
  output logic [7:0]        m_arlen,
  output logic [2:0]        m_arsize,
  output logic [1:0]        m_arburst,
  output logic              m_arvalid,
  input  logic              m_arready,
  input  logic [63:0]       m_rdata,
  input  logic [1:0]        m_rresp,
  input  logic              m_rlast,
  input  logic              m_rvalid,
  output logic              m_rready,
  output logic [63:0]       m_awaddr,
  output logic [7:0]        m_awlen,
  output logic [2:0]        m_awsize,
  output logic [1:0]        m_awburst,
  output logic              m_awvalid,
  input  logic              m_awready,
  output logic [63:0]       m_wdata,
  output logic [7:0]        m_wstrb,
  output logic              m_wlast,
  output logic              m_wvalid,
  input  logic              m_wready,
  input  logic [1:0]        m_bresp,
  input  logic              m_bvalid,
  output logic              m_bready,
  // counters
  output logic [31:0]       cnt_reads,     // memory reads (cache misses that needed the word)
  output logic [31:0]       cnt_writes,    // memory writes
  output logic [31:0]       cnt_errors,    // read or write responses other than OKAY
  output logic [31:0]       cnt_stalls     // cycles a command waited for room (cmd_valid && !cmd_ready)
);
  localparam logic [1:0] LAD_QUERY = 2'd1, LAD_CLEAR = 2'd2;   // else LAD_UPDATE (0)
  localparam int WI_W = TB - 6;             // L0 word index bits
  localparam int L1W  = 1 << WI_W;          // L0 words per book side
  localparam int GW   = L1W < 64 ? L1W : 64;
  localparam int BGW  = L1W < 16 ? L1W : 16;  // the command's L1 bit: group selected in E_L1, bit in E_L1B
  localparam int NG   = L1W / GW;
  localparam int XW   = BS_W + TB + 1;      // word index in the region
  localparam int CI_W = $clog2(NC);
  localparam int WQ_W = $clog2(MAXW);
  localparam int WC_W = $clog2(MAXW + 1);
  localparam int QD   = 1 << QAW;

  // ---------------------------------------------------------------- helpers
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
  function automatic logic [XW-1:0] lad_x(input logic [BS_W-1:0] bs, input logic [TB-1:0] t);
    return {1'b0, bs, t};
  endfunction
  function automatic logic [XW-1:0] l0_x(input logic [BS_W-1:0] bs, input logic [WI_W-1:0] w);
    return {1'b1, 6'd0, bs, w};
  endfunction

  // ---------------------------------------------------------------- command FIFO
  typedef struct packed {
    logic [1:0]      op;
    logic [BS_W-1:0] bs;
    logic [TB-1:0]   tick;
    logic            all;
    logic            abs;
    logic [43:0]     dq;
    logic [19:0]     dc;
  } cmd_t;
  cmd_t            q_mem [QD];
  logic [QAW:0]    q_wp, q_rp;
  wire             q_empty = q_wp == q_rp;
  assign cmd_ready = q_wp - q_rp != (QAW+1)'(QD);
  logic            q_pop;
  always_ff @(posedge clk) begin
    if (cmd_valid && cmd_ready)
      q_mem[q_wp[QAW-1:0]] <= '{op: cmd_op, bs: cmd_bs, tick: cmd_tick, all: cmd_all, abs: cmd_abs, dq: cmd_dq, dc: cmd_dc};
    if (rst) begin
      q_wp <= '0;
      q_rp <= '0;
      cnt_stalls <= '0;
    end else begin
      if (cmd_valid && cmd_ready) q_wp <= q_wp + 1'b1;
      if (q_pop) q_rp <= q_rp + 1'b1;
      if (cmd_valid && !cmd_ready) cnt_stalls <= cnt_stalls + 32'd1;
    end
  end
  wire cmd_t q_head = q_mem[q_rp[QAW-1:0]];

  // ---------------------------------------------------------------- L1 rows (on chip)
  logic [L1W-1:0]  l1_mem [1 << BS_W];
  logic [L1W-1:0]  l1_rd;
  logic            l1_we;
  logic [BS_W-1:0] l1_wa, l1_ra;
  logic [L1W-1:0]  l1_wd;
  always_ff @(posedge clk) begin
    if (l1_we) l1_mem[l1_wa] <= l1_wd;
    l1_rd <= l1_mem[l1_ra];
  end

  // ---------------------------------------------------------------- word cache
  logic          c_val [NC];
  logic [XW-1:0] c_tag [NC];
  logic [63:0]   c_dat [NC];
  logic [WC_W-1:0] c_wn [NC];        // writes outstanding
  logic [NC-1:0] c_hit;              // registered compare with acc_x
  logic [CI_W-1:0] vptr;             // replacement pointer

  // write queue: issued in order, retired by B in order
  logic [XW-1:0]   wq_x [MAXW];
  logic [63:0]     wq_d [MAXW];
  logic [CI_W-1:0] wq_e [MAXW];
  logic [WQ_W:0]   wq_wp, wq_ip, wq_bp;   // push, issue, retire
  wire             wq_room = wq_wp - wq_bp != (WQ_W+1)'(MAXW);
  logic            aw_done, w_done;

  // ---------------------------------------------------------------- engine
  typedef enum logic [4:0] {
    E_INIT, E_IDLE, E_L1, E_L1B, E_CLR2,
    E_U_L0, E_U_LAD, E_U_ADD, E_U_PUT, E_U_W0, E_U_PUT0,
    E_Q_W0, E_Q_W0M, E_Q_W0I, E_Q_G1, E_Q_G2, E_Q_G3, E_Q_SEL, E_Q_W1, E_Q_W1I, E_Q_LAD, E_Q_RSP,
    E_A_CMP, E_A_SEL, E_A_VIC, E_A_AR, E_A_R
  } st_t;
  st_t state, ret;

  cmd_t            c;            // the command in hand
  logic [L1W-1:0]  l1_q;
  logic [BGW-1:0]  l1_grp;       // the BGW bits of l1_q around the command's L1 bit
  wire             l1_bit = l1_grp[32'(c.tick[TB-1:6]) % BGW];  // (its tick's L0 word)
  logic [BS_W:0]   init_i;
  // access unit: find acc_x in the cache (reading memory on a miss unless
  // acc_nord), leave its entry in acc_e and its data in acc_d, return to ret
  logic [XW-1:0]   acc_x;
  logic            acc_nord;
  logic [CI_W-1:0] acc_e;
  logic [63:0]     acc_d;
  logic            pin_v;        // an entry the command holds (not replaced)
  logic [CI_W-1:0] pin_e;
  // update
  logic            u_wv, u_bit;
  logic [63:0]     u_l0, u_l0n;
  logic            u_same, u_l0n_nz;  // registered with u_l0n: u_l0n == u_l0, u_l0n != 0
  logic [43:0]     u_nq;
  logic [19:0]     u_nc;
  logic [CI_W-1:0] u_e0;
  // query
  wire             q_bid = !c.bs[0];
  logic [63:0]     q_w0m, q_w1;
  logic            q_w0f;
  logic [L1W-1:0]  q_l1m;
  logic [NG-1:0]   q_gany;
  logic [NG-1:0][GW-1:0] q_goh;
  logic [$clog2(GW)-1:0] q_gidx [NG];
  logic            q_l1f;
  logic [WI_W-1:0] q_l1i;
  logic [TB-1:0]   q_tick;
  // put: write acc_e's word (the entry the command holds) through
  logic            put_v;
  logic [63:0]     put_d;
  logic [CI_W-1:0] put_e;

  assign ready = state != E_INIT;
  assign idle = state == E_IDLE && q_empty && wq_wp == wq_bp;
  assign q_pop = state == E_IDLE && !q_empty && !l1_we;   // an L1 write lands at the end of this cycle

  always_comb begin
    l1_ra = q_head.bs;
    if (state != E_IDLE) l1_ra = c.bs;
  end

  // Victim candidates: no write outstanding, not held by the command.
  // Registered (one cycle old when E_A_VIC uses them): meanwhile writes
  // outstanding only retire, the pin is not set, and validity changes only in
  // the access unit itself after the choice, so an old value can only call an
  // entry ineligible that has just become eligible (one more spin).
  logic [NC-1:0] elig, elig_q;
  logic [NC-1:0] inv_el;
  logic          inv_any, inv_any_q;
  logic [CI_W-1:0] inv_i, inv_i_q;
  always_comb begin
    for (int i = 0; i < NC; i++) elig[i] = c_wn[i] == '0 && !(pin_v && pin_e == CI_W'(i));
    for (int i = 0; i < NC; i++) inv_el[i] = elig[i] && !c_val[i];
    inv_any = inv_el != '0;
    inv_i = '0;
    for (int i = NC - 1; i >= 0; i--)
      if (inv_el[i]) inv_i = CI_W'(i);
  end
  always_ff @(posedge clk) begin
    elig_q <= elig;
    inv_any_q <= inv_any;
    inv_i_q <= inv_i;
  end

  // the hit entry (c_hit is one-hot): AND-OR, not a priority multiplexer
  logic [63:0]     hit_d;
  logic [CI_W-1:0] hit_e;
  always_comb begin
    hit_d = '0;
    hit_e = '0;
    for (int i = 0; i < NC; i++) begin
      hit_d = hit_d | (c_dat[i] & {64{c_hit[i]}});
      hit_e = hit_e | (CI_W'(i) & {CI_W{c_hit[i]}});
    end
  end

  task automatic access(input logic [XW-1:0] x, input logic nord, input st_t r);
    acc_x <= x;
    acc_nord <= nord;
    ret <= r;
    state <= E_A_CMP;
  endtask

  task automatic finish_query(input logic found);
    rsp_valid <= 1'b1;
    rsp_found <= found;
    state <= E_IDLE;
  endtask

  always_ff @(posedge clk) begin
    l1_we <= 1'b0;
    rsp_valid <= 1'b0;
    put_v <= 1'b0;
    for (int i = 0; i < NC; i++) c_hit[i] <= c_val[i] && c_tag[i] == acc_x;
    if (rst) begin
      state <= E_INIT;
      init_i <= '0;
      vptr <= '0;
      pin_v <= 1'b0;
      m_arvalid <= 1'b0;
      cnt_reads <= '0;
      for (int i = 0; i < NC; i++) c_val[i] <= 1'b0;
    end else begin
      case (state)
        E_INIT: begin
          l1_we <= 1'b1;
          l1_wa <= init_i[BS_W-1:0];
          l1_wd <= '0;
          init_i <= init_i + 1'b1;
          if (init_i == (BS_W+1)'((1 << BS_W) - 1)) state <= E_IDLE;
        end

        E_IDLE: if (!q_empty && !l1_we) begin
          c <= q_head;
          state <= E_L1;
        end

        E_L1: begin  // the command's L1 row arrives (registered: the bit select reads it next)
          l1_q <= l1_rd;
          l1_grp <= l1_rd[(32'(c.tick[TB-1:6]) / BGW) * BGW +: BGW];   // the bit's group; the bit in E_L1B
          if (c.op == LAD_CLEAR) begin
            l1_we <= 1'b1;
            l1_wa <= {c.bs[BS_W-1:1], 1'b0};
            l1_wd <= '0;
            state <= E_CLR2;
          end else begin
            state <= E_L1B;
          end
        end

        E_L1B: begin
          case (c.op)
            LAD_QUERY: begin
              for (int i = 0; i < L1W; i++)
                q_l1m[i] <= l1_q[i] && (c.all || (q_bid ? WI_W'(i) < c.tick[TB-1:6] : WI_W'(i) > c.tick[TB-1:6]));
              if (!c.all && l1_bit) access(l0_x(c.bs, c.tick[TB-1:6]), 1'b0, E_Q_W0);
              else state <= E_Q_G1;
            end
            default: begin  // LAD_UPDATE (and the unused code 3)
              u_wv <= l1_bit;
              if (l1_bit) access(l0_x(c.bs, c.tick[TB-1:6]), 1'b0, E_U_L0);
              else begin
                u_l0 <= '0;
                u_bit <= 1'b0;
                access(lad_x(c.bs, c.tick), 1'b1, E_U_ADD);
              end
            end
          endcase
        end

        E_CLR2: begin
          l1_we <= 1'b1;
          l1_wa <= {c.bs[BS_W-1:1], 1'b1};
          l1_wd <= '0;
          state <= E_IDLE;
        end

        // ------------------------------------------------------------ update
        E_U_L0: begin  // L0 word in acc_d (entry held while the ladder entry is fetched)
          u_l0 <= acc_d;
          u_e0 <= acc_e;
          u_bit <= acc_d[c.tick[5:0]];
          pin_v <= 1'b1;
          pin_e <= acc_e;
          access(lad_x(c.bs, c.tick), c.abs || !acc_d[c.tick[5:0]], E_U_ADD);
        end

        E_U_ADD: begin  // ladder entry in acc_d (empty unless its L0 bit is set)
          logic [63:0] o;
          o = u_bit && !c.abs ? acc_d : 64'd0;
          u_nq <= o[63:20] + c.dq;
          u_nc <= o[19:0] + c.dc;
          state <= E_U_PUT;
        end

        E_U_PUT: begin  // write the entry (an emptied level is not written: its L0 bit goes)
          logic nz;
          logic [63:0] b;
          nz = u_nc != 20'd0;
          b = 64'd1 << c.tick[5:0];
          u_l0n <= nz ? u_l0 | b : u_l0 & ~b;
          u_same <= u_bit == nz;  // u_bit = u_l0[tick]
          u_l0n_nz <= nz || (u_l0 & ~b) != 64'd0;
          if (wq_room) begin
            if (nz) begin
              put_v <= 1'b1;
              put_e <= acc_e;
              put_d <= {u_nq, u_nc};
            end
            state <= E_U_W0;
          end
        end

        E_U_W0: begin  // L0 word changed: its entry (held, or found / made now)
          pin_v <= 1'b0;
          if (u_same) begin
            state <= E_IDLE;
          end else if (u_wv) begin
            acc_e <= u_e0;
            state <= E_U_PUT0;
          end else begin
            access(l0_x(c.bs, c.tick[TB-1:6]), 1'b1, E_U_PUT0);
          end
        end

        E_U_PUT0: if (wq_room && !put_v) begin
          put_v <= 1'b1;
          put_e <= acc_e;
          put_d <= u_l0n;
          if (u_l0n_nz != u_wv) begin
            logic [L1W-1:0] r;
            r = l1_q;
            r[c.tick[TB-1:6]] = u_l0n_nz;
            l1_we <= 1'b1;
            l1_wa <= c.bs;
            l1_wd <= r;
          end
          state <= E_IDLE;
        end

        // ------------------------------------------------------------ query
        E_Q_W0: begin  // start's L0 word: set bits worse than start
          for (int i = 0; i < 64; i++)
            q_w0m[i] <= acc_d[i] && (q_bid ? 6'(i) < c.tick[5:0] : 6'(i) > c.tick[5:0]);
          state <= E_Q_W0M;
        end

        E_Q_W0M: begin  // the best of them (one-hot)
          q_w1 <= iso64(q_w0m, q_bid);
          q_w0f <= q_w0m != 64'd0;
          state <= E_Q_W0I;
        end

        E_Q_W0I: begin
          if (q_w0f) begin
            q_tick <= {c.tick[TB-1:6], enc64(q_w1)};
            access(lad_x(c.bs, {c.tick[TB-1:6], enc64(q_w1)}), 1'b0, E_Q_RSP);
          end else begin
            state <= E_Q_G1;
          end
        end

        E_Q_G1: begin  // L1 search: groups of GW bits
          for (int g = 0; g < NG; g++) begin
            q_gany[g] <= q_l1m[g*GW +: GW] != '0;
            q_goh[g] <= iso_g(q_l1m[g*GW +: GW], q_bid);
          end
          state <= E_Q_G2;
        end

        E_Q_G2: begin
          for (int g = 0; g < NG; g++) q_gidx[g] <= enc_g(q_goh[g]);
          state <= E_Q_G3;
        end

        E_Q_G3: begin
          logic [WI_W-1:0] li;
          li = '0;
          if (q_bid) begin
            for (int g = 0; g < NG; g++)
              if (q_gany[g]) li = WI_W'(g * GW) + WI_W'(q_gidx[g]);
          end else begin
            for (int g = NG - 1; g >= 0; g--)
              if (q_gany[g]) li = WI_W'(g * GW) + WI_W'(q_gidx[g]);
          end
          q_l1f <= q_gany != '0;
          q_l1i <= li;
          state <= E_Q_SEL;
        end

        E_Q_SEL: begin
          if (q_l1f) access(l0_x(c.bs, q_l1i), 1'b0, E_Q_W1);
          else finish_query(1'b0);   // no deeper level
        end

        E_Q_W1: begin  // that L0 word (non-zero: its L1 bit is set)
          q_w1 <= iso64(acc_d, q_bid);
          state <= E_Q_W1I;
        end

        E_Q_W1I: begin
          q_tick <= {q_l1i, enc64(q_w1)};
          access(lad_x(c.bs, {q_l1i, enc64(q_w1)}), 1'b0, E_Q_RSP);
        end

        E_Q_RSP: begin  // the level's entry in acc_d
          rsp_tick <= q_tick;
          rsp_qty <= acc_d[63:20];
          rsp_cnt <= acc_d[19:0];
          finish_query(1'b1);
        end

        // ------------------------------------------------------------ access unit
        E_A_CMP: state <= E_A_SEL;   // c_hit is registered with acc_x this cycle

        E_A_SEL: begin
          if (c_hit != '0) begin
            acc_e <= hit_e;
            acc_d <= hit_d;
            state <= ret;
          end else begin
            state <= E_A_VIC;
          end
        end

        E_A_VIC: begin  // pick the victim (spins past entries that cannot go)
          if (inv_any_q || elig_q[vptr]) begin
            logic [CI_W-1:0] v;
            v = inv_any_q ? inv_i_q : vptr;
            if (!inv_any_q) vptr <= vptr + 1'b1;
            acc_e <= v;
            c_val[v] <= 1'b1;
            c_tag[v] <= acc_x;
            if (acc_nord) begin
              acc_d <= '0;
              state <= ret;
            end else begin
              c_val[v] <= 1'b0;       // valid once the data is in
              m_araddr <= cfg_base + {{(64-XW-3){1'b0}}, acc_x, 3'b000};
              m_arvalid <= 1'b1;
              cnt_reads <= cnt_reads + 32'd1;
              state <= E_A_AR;
            end
          end else begin
            vptr <= vptr + 1'b1;
          end
        end

        E_A_AR: if (m_arready) begin
          m_arvalid <= 1'b0;
          state <= E_A_R;
        end

        E_A_R: if (m_rvalid) begin
          c_val[acc_e] <= 1'b1;
          acc_d <= m_rdata;
          state <= ret;
        end

        default: state <= E_IDLE;
      endcase
    end
    // put: the entry's data and the write queue
    if (put_v) c_dat[put_e] <= put_d;
    if (state == E_A_R && m_rvalid) c_dat[acc_e] <= m_rdata;
  end
  assign m_rready = state == E_A_R;
  assign m_arlen = 8'd0;
  assign m_arsize = 3'd3;
  assign m_arburst = 2'b01;

  // ---------------------------------------------------------------- write queue and AXI write channels
  always_ff @(posedge clk) begin
    if (put_v) begin
      wq_x[wq_wp[WQ_W-1:0]] <= c_tag[put_e];
      wq_d[wq_wp[WQ_W-1:0]] <= put_d;
      wq_e[wq_wp[WQ_W-1:0]] <= put_e;
    end
    if (rst) begin
      wq_wp <= '0;
      wq_ip <= '0;
      wq_bp <= '0;
      aw_done <= 1'b0;
      w_done <= 1'b0;
      cnt_writes <= '0;
      cnt_errors <= '0;
      for (int i = 0; i < NC; i++) c_wn[i] <= '0;
    end else begin
      if (put_v) wq_wp <= wq_wp + 1'b1;
      // the head of the issue pointer: AW and W independently, then the next
      if (wq_ip != wq_wp) begin
        logic awd, wd;
        awd = aw_done || (m_awvalid && m_awready);
        wd = w_done || (m_wvalid && m_wready);
        if (awd && wd) begin
          wq_ip <= wq_ip + 1'b1;
          aw_done <= 1'b0;
          w_done <= 1'b0;
          cnt_writes <= cnt_writes + 32'd1;
        end else begin
          aw_done <= awd;
          w_done <= wd;
        end
      end
      if (m_bvalid) wq_bp <= wq_bp + 1'b1;
      cnt_errors <= cnt_errors + 32'(m_bvalid && m_bresp != 2'b00) + 32'(m_rvalid && m_rready && m_rresp != 2'b00);
      for (int i = 0; i < NC; i++)
        c_wn[i] <= c_wn[i] + WC_W'(put_v && put_e == CI_W'(i))
                           - WC_W'(m_bvalid && wq_e[wq_bp[WQ_W-1:0]] == CI_W'(i));
    end
  end
  wire [WQ_W-1:0] wi = wq_ip[WQ_W-1:0];
  assign m_awvalid = wq_ip != wq_wp && !aw_done;
  assign m_awaddr = cfg_base + {{(64-XW-3){1'b0}}, wq_x[wi], 3'b000};
  assign m_awlen = 8'd0;
  assign m_awsize = 3'd3;
  assign m_awburst = 2'b01;
  assign m_wvalid = wq_ip != wq_wp && !w_done;
  assign m_wdata = wq_d[wi];
  assign m_wstrb = 8'hFF;
  assign m_wlast = 1'b1;
  assign m_bready = 1'b1;

  /* verilator lint_off UNUSEDSIGNAL */
  wire unused = m_rlast;
  /* verilator lint_on UNUSEDSIGNAL */
`ifdef VERILATOR
  always_ff @(posedge clk)
    if (!rst && (state == E_U_W0 || state == E_U_PUT0) && (u_same != (u_l0n == u_l0) || u_l0n_nz != (u_l0n != 64'd0)))
      $error("price_ladder: registered L0 flags differ");
`endif
endmodule
