// The OMD-C core as the board shell sees it: two MAC receive streams in, an
// AXI4-Lite slave for control (omdc_regs.sv), an AXI4 write master for the
// snapshot records (to the PCIe bridge's slave port, i.e. host memory).
//
//   MAC A/B ─► frame_inject ─► omdc_top ─► snap_dma ─► axi_line_writer ─► AXI4 (host ring)
//                              ▲            ▲
//   AXI4-Lite ─► omdc_regs ────┴────────────┘     ns clock (now_ns)
//
// Everything runs on one clock (the MAC's 322 MHz receive clock in the
// intended build); the shell puts clock converters on the AXI interfaces.
//
// The ns clock adds TIME_INC (8.24 fixed point ns per cycle) every cycle and
// can be loaded by software (or, later, disciplined by PTP). A frame's
// receive time is now_ns at its first beat out of the MAC (eth_udp_rx
// samples it there; the MAC's own latency is constant and not included).

module omdc_system #(
  parameter int CH_W   = 4,
  parameter int NCH    = 4,
  parameter int MAXH   = 7,
  parameter int NTAB   = 8,
  parameter int FIFO_WORDS = 2048,
  parameter int EVQ_AW = 12,
  parameter int NREC   = 4,
  parameter int REC_AW = 12,
  parameter int SLOT_W = 5,
  parameter int TB     = 15,
  parameter int BB_MAX = 12,
  parameter int NSTASH = 16,
  parameter int DMAX   = 10,
  parameter int LAD_NC = 16,    // price ladder word cache entries
  parameter int LAD_MAXW = 8,   // price ladder writes outstanding
  parameter int SQ_AW  = 4,     // snapshot record FIFO
  parameter int DW     = 512,   // AXI4 write data width
  parameter int MAX_OUT = 16
) (
  input  logic              clk,
  input  logic              rst,
  // MAC receive streams
  input  logic              a_valid,
  input  logic [31:0]       a_data,
  input  logic [3:0]        a_keep,
  input  logic              a_last,
  input  logic              a_err,
  input  logic              b_valid,
  input  logic [31:0]       b_data,
  input  logic [3:0]        b_keep,
  input  logic              b_last,
  input  logic              b_err,
  // AXI4-Lite control
  input  logic              s_awvalid,
  output logic              s_awready,
  input  logic [11:0]       s_awaddr,
  input  logic              s_wvalid,
  output logic              s_wready,
  input  logic [31:0]       s_wdata,
  output logic              s_bvalid,
  input  logic              s_bready,
  output logic [1:0]        s_bresp,
  input  logic              s_arvalid,
  output logic              s_arready,
  input  logic [11:0]       s_araddr,
  output logic              s_rvalid,
  input  logic              s_rready,
  output logic [31:0]       s_rdata,
  output logic [1:0]        s_rresp,
  // AXI4 write master (snapshot records)
  output logic              m_awvalid,
  input  logic              m_awready,
  output logic [63:0]       m_awaddr,
  output logic [7:0]        m_awlen,
  output logic [2:0]        m_awsize,
  output logic [1:0]        m_awburst,
  output logic              m_wvalid,
  input  logic              m_wready,
  output logic [DW-1:0]     m_wdata,
  output logic [DW/8-1:0]   m_wstrb,
  output logic              m_wlast,
  input  logic              m_bvalid,
  output logic              m_bready,
  input  logic [1:0]        m_bresp,
  // AXI4 master, 64-bit (price ladder: HBM / DDR)
  output logic [63:0]       m_lad_araddr,
  output logic [7:0]        m_lad_arlen,
  output logic [2:0]        m_lad_arsize,
  output logic [1:0]        m_lad_arburst,
  output logic              m_lad_arvalid,
  input  logic              m_lad_arready,
  input  logic [63:0]       m_lad_rdata,
  input  logic [1:0]        m_lad_rresp,
  input  logic              m_lad_rlast,
  input  logic              m_lad_rvalid,
  output logic              m_lad_rready,
  output logic [63:0]       m_lad_awaddr,
  output logic [7:0]        m_lad_awlen,
  output logic [2:0]        m_lad_awsize,
  output logic [1:0]        m_lad_awburst,
  output logic              m_lad_awvalid,
  input  logic              m_lad_awready,
  output logic [63:0]       m_lad_wdata,
  output logic [7:0]        m_lad_wstrb,
  output logic              m_lad_wlast,
  output logic              m_lad_wvalid,
  input  logic              m_lad_wready,
  input  logic [1:0]        m_lad_bresp,
  input  logic              m_lad_bvalid,
  output logic              m_lad_bready,
  output logic [63:0]       now_ns
);
  localparam int NCNT = 72;

  // ---------------------------------------------------------------- ns clock
  logic [31:0] time_inc;
  logic        time_load;
  logic [63:0] time_load_val;
  logic [23:0] frac;
  wire  [24:0] frac_sum = {1'b0, frac} + {1'b0, time_inc[23:0]};
  always_ff @(posedge clk) begin
    if (rst) begin
      now_ns <= '0;
      frac <= '0;
    end else if (time_load) begin
      now_ns <= time_load_val;
      frac <= '0;
    end else begin
      frac <= frac_sum[23:0];
      now_ns <= now_ns + {56'd0, time_inc[31:24]} + {63'd0, frac_sum[24]};
    end
  end

  // ---------------------------------------------------------------- frame injector
  // Test frames from the host (INJ_* registers) in place of a port's MAC.
  logic [1:0]  inj_mode, inj_sel;
  logic [11:0] inj_len;
  logic        inj_go, inj_go_port, inj_go_err, inj_buf_we, inj_busy;
  logic [8:0]  inj_buf_addr;
  logic [31:0] inj_buf_data, inj_count;
  logic        ca_valid, ca_last, ca_err, cb_valid, cb_last, cb_err;
  logic [31:0] ca_data, cb_data;
  logic [3:0]  ca_keep, cb_keep;

  frame_inject u_inj (
    .clk, .rst, .mode(inj_mode), .buf_we(inj_buf_we), .buf_addr(inj_buf_addr), .buf_data(inj_buf_data),
    .go(inj_go), .go_port(inj_go_port), .go_err(inj_go_err), .len(inj_len), .busy(inj_busy), .sel(inj_sel),
    .count(inj_count),
    .mac_a_valid(a_valid), .mac_a_data(a_data), .mac_a_keep(a_keep), .mac_a_last(a_last), .mac_a_err(a_err),
    .mac_b_valid(b_valid), .mac_b_data(b_data), .mac_b_keep(b_keep), .mac_b_last(b_last), .mac_b_err(b_err),
    .a_valid(ca_valid), .a_data(ca_data), .a_keep(ca_keep), .a_last(ca_last), .a_err(ca_err),
    .b_valid(cb_valid), .b_data(cb_data), .b_keep(cb_keep), .b_last(cb_last), .b_err(cb_err));

  // ---------------------------------------------------------------- receive time stamps
  // eth_udp_rx takes the stamp of a frame at its first beat.
  wire [63:0] a_ts = now_ns;
  wire [63:0] b_ts = now_ns;

  // ---------------------------------------------------------------- registers
  logic                    flush, cfg_pause, cfg_late_join, cfg_snap_enable;
  logic [3:0]              cfg_depth;
  logic [4:0]              cfg_bucket_bits;
  logic [63:0]             cfg_hold_ns, cfg_dedup_ns;
  logic                    tab_we, tab_valid, tab_line;
  logic [$clog2(NTAB)-1:0] tab_idx;
  logic [31:0]             tab_ip;
  logic [15:0]             tab_port;
  logic [CH_W-1:0]         tab_ch;
  logic                    cfg_sec_we, cfg_sec_valid, cfg_slot_we, cfg_slot_valid, cfg_band_we, cfg_band_valid;
  logic [16:0]             cfg_sec_addr, cfg_slot_sec;
  logic [SLOT_W-1:0]       cfg_sec_slot, cfg_slot_idx;
  logic [2:0]              cfg_slot_tab, cfg_band_tab;
  logic [CH_W-1:0]         cfg_slot_ch;
  logic [3:0]              cfg_band_idx;
  logic [31:0]             cfg_band_lo, cfg_band_upper, cfg_band_step, cfg_band_base;
  logic [32:0]             cfg_band_recip;
  logic                    cfg_rec_we, cfg_rec_valid;
  logic [$clog2(NREC)-1:0] cfg_rec_idx;
  logic [CH_W-1:0]         cfg_rec_refresh, cfg_rec_rt;
  logic [63:0]             cfg_ring_base;
  logic [4:0]              cfg_ring_log2;
  logic [31:0]             host_consumed;
  logic                    idle, engine_idle, snap_idle, axi_idle;
  logic [NREC-1:0]         rec_live;
  logic [31:0]             rec_started, rec_written, snap_dropped, axi_lines, axi_errors;
  logic [SQ_AW:0]          snap_fifo_high;
  logic [EVQ_AW:0]         ev_fifo_high;
  logic [NCNT*32-1:0]      counters;
  logic [63:0]             cfg_lad_base;

  omdc_regs #(.CH_W(CH_W), .SLOT_W(SLOT_W), .DMAX(DMAX), .NREC(NREC), .NTAB(NTAB), .EVQ_AW(EVQ_AW), .TB(TB),
              .NCNT(NCNT)) u_regs (
    .clk, .rst,
    .s_awvalid, .s_awready, .s_awaddr, .s_wvalid, .s_wready, .s_wdata, .s_bvalid, .s_bready, .s_bresp,
    .s_arvalid, .s_arready, .s_araddr, .s_rvalid, .s_rready, .s_rdata, .s_rresp,
    .flush, .cfg_pause, .cfg_late_join, .cfg_snap_enable, .cfg_depth, .cfg_bucket_bits, .cfg_hold_ns,
    .cfg_dedup_ns, .time_inc, .time_load, .time_load_val, .now_ns,
    .tab_we, .tab_idx, .tab_valid, .tab_ip, .tab_port, .tab_ch, .tab_line,
    .cfg_sec_we, .cfg_sec_addr, .cfg_sec_valid, .cfg_sec_slot,
    .cfg_slot_we, .cfg_slot_idx, .cfg_slot_valid, .cfg_slot_sec, .cfg_slot_tab, .cfg_slot_ch,
    .cfg_band_we, .cfg_band_tab, .cfg_band_idx, .cfg_band_valid, .cfg_band_lo, .cfg_band_upper,
    .cfg_band_step, .cfg_band_base, .cfg_band_recip,
    .cfg_rec_we, .cfg_rec_idx, .cfg_rec_valid, .cfg_rec_refresh, .cfg_rec_rt,
    .cfg_ring_base, .cfg_ring_log2, .host_consumed, .cfg_lad_base,
    .inj_mode, .inj_len, .inj_go, .inj_go_port, .inj_go_err, .inj_buf_we, .inj_buf_addr, .inj_buf_data,
    .inj_busy, .inj_sel, .inj_count,
    .st_idle(idle), .st_engine_idle(engine_idle), .st_snap_idle(snap_idle), .st_axi_idle(axi_idle),
    .st_rec_live(rec_live), .st_rec_started(rec_started), .st_rec_written(rec_written),
    .st_snap_dropped(snap_dropped), .st_snap_fifo_high(32'(snap_fifo_high)), .st_axi_lines(axi_lines),
    .st_axi_errors(axi_errors), .counters);

  // ---------------------------------------------------------------- core
  logic                 snap_valid, snap_odd, snap_stale;
  logic [SLOT_W-1:0]    snap_slot;
  logic [16:0]          snap_sec;
  logic [CH_W-1:0]      snap_ch;
  logic [31:0]          snap_seq;
  logic [3:0]           snap_op, snap_nb, snap_na;
  logic [63:0]          snap_ts;
  logic [DMAX*32-1:0]   snap_bid_price, snap_ask_price;
  logic [DMAX*44-1:0]   snap_bid_qty, snap_ask_qty;
  logic [DMAX*20-1:0]   snap_bid_cnt, snap_ask_cnt;
  logic                 snap_hold;
  // Counters in the order of omdc_regs.hpp (kCounterNames).
  logic [31:0] c [NCNT];

  omdc_top #(.CH_W(CH_W), .NCH(NCH), .MAXH(MAXH), .NTAB(NTAB), .FIFO_WORDS(FIFO_WORDS), .EVQ_AW(EVQ_AW),
             .NREC(NREC), .REC_AW(REC_AW), .SLOT_W(SLOT_W), .TB(TB), .BB_MAX(BB_MAX), .NSTASH(NSTASH),
             .DMAX(DMAX), .LAD_NC(LAD_NC), .LAD_MAXW(LAD_MAXW)) u_top (
    .clk, .rst,
    .a_valid(ca_valid), .a_data(ca_data), .a_keep(ca_keep), .a_last(ca_last), .a_err(ca_err), .a_ts,
    .b_valid(cb_valid), .b_data(cb_data), .b_keep(cb_keep), .b_last(cb_last), .b_err(cb_err), .b_ts,
    .tab_we, .tab_idx, .tab_valid, .tab_ip, .tab_port, .tab_ch, .tab_line,
    .cfg_hold_ns, .cfg_dedup_ns, .now_ns, .flush, .time_load,
    .cfg_pause, .snap_hold, .cfg_depth, .cfg_bucket_bits, .cfg_sec_we, .cfg_sec_addr, .cfg_sec_valid, .cfg_sec_slot,
    .cfg_slot_we, .cfg_slot_idx, .cfg_slot_valid, .cfg_slot_sec, .cfg_slot_tab, .cfg_slot_ch,
    .cfg_band_we, .cfg_band_tab, .cfg_band_idx, .cfg_band_valid, .cfg_band_lo, .cfg_band_upper,
    .cfg_band_step, .cfg_band_base, .cfg_band_recip,
    .cfg_late_join, .cfg_rec_we, .cfg_rec_idx, .cfg_rec_valid, .cfg_rec_refresh, .cfg_rec_rt, .rec_live,
    .snap_valid, .snap_slot, .snap_odd, .snap_sec, .snap_ch, .snap_seq, .snap_op, .snap_stale, .snap_ts,
    .snap_nb, .snap_na, .snap_bid_price, .snap_bid_qty, .snap_bid_cnt, .snap_ask_price, .snap_ask_qty,
    .snap_ask_cnt, .idle, .engine_idle,
    .cfg_lad_base,
    .m_lad_araddr, .m_lad_arlen, .m_lad_arsize, .m_lad_arburst, .m_lad_arvalid, .m_lad_arready, .m_lad_rdata,
    .m_lad_rresp, .m_lad_rlast, .m_lad_rvalid, .m_lad_rready, .m_lad_awaddr, .m_lad_awlen, .m_lad_awsize,
    .m_lad_awburst, .m_lad_awvalid, .m_lad_awready, .m_lad_wdata, .m_lad_wstrb, .m_lad_wlast, .m_lad_wvalid,
    .m_lad_wready, .m_lad_bresp, .m_lad_bvalid, .m_lad_bready,
    .cnt_frames_a(c[0]), .cnt_frames_b(c[1]), .cnt_fifo_overflows(c[2]), .cnt_gaps(c[3]), .cnt_messages(c[4]),
    .cnt_accepted_a(c[5]), .cnt_accepted_b(c[6]), .cnt_frame_errors(c[7]), .cnt_packets(c[8]),
    .cnt_heartbeats(c[9]), .cnt_malformed(c[10]), .cnt_duplicate(c[11]), .cnt_partial(c[12]), .cnt_held(c[13]),
    .cnt_filled(c[14]), .cnt_missing(c[15]), .cnt_hb_gaps(c[16]), .cnt_resets(c[17]), .cnt_dup_resets(c[18]),
    .cnt_reset_plus_one(c[19]), .cnt_late_joins(c[20]), .cnt_dropped_held(c[21]), .cnt_pool_exhausted(c[22]),
    .cnt_store_errors(c[23]), .cnt_short(c[24]), .cnt_bad_side(c[25]), .cnt_malformed_stream(c[26]),
    .cnt_ev_queued(c[27]), .cnt_ev_dropped(c[28]), .cnt_ev_markers(c[29]), .ev_fifo_high,
    .cnt_unsubscribed(c[31]), .cnt_adds(c[32]), .cnt_modifies(c[33]), .cnt_deletes(c[34]),
    .cnt_unknown_order(c[35]), .cnt_duplicate_add(c[36]), .cnt_side_mismatch(c[37]), .cnt_bad_price(c[38]),
    .cnt_market_orders(c[39]), .cnt_table_full(c[40]), .cnt_book_clears(c[41]), .cnt_snapshots(c[42]),
    .cnt_stash_used(c[43]), .cnt_stash_high(c[44]), .cnt_kicks(c[45]), .cnt_busy_cycles(c[46]),
    .cnt_rec_late_joins(c[47]), .cnt_rec_gaps(c[48]), .cnt_rec_drs(c[49]), .cnt_rec_recovered(c[50]),
    .cnt_rec_snapshots_complete(c[51]), .cnt_rec_snapshots_too_old(c[52]), .cnt_rec_snapshots_broken(c[53]),
    .cnt_rec_refresh_applied(c[54]), .cnt_rec_refresh_ignored(c[55]), .cnt_rec_buffered(c[56]),
    .cnt_rec_buffered_applied(c[57]), .cnt_rec_buffered_discarded(c[58]), .cnt_rec_buffer_restarts(c[59]),
    .cnt_line_b_events(c[60]), .cnt_lad_reads(c[61]), .cnt_lad_writes(c[62]), .cnt_lad_errors(c[63]),
    .cnt_lad_stalls(c[64]));

  assign c[30] = 32'(ev_fifo_high);
  for (genvar i = 65; i < NCNT; i++) begin : g_spare
    assign c[i] = '0;
  end
  // Registered once more: the counters fan out to the register file's read
  // multiplexer far from where they are counted.
  always_ff @(posedge clk)
    for (int i = 0; i < NCNT; i++) counters[32*i +: 32] <= c[i];

  // ---------------------------------------------------------------- snapshot output
  logic          wl_valid, wl_ready;
  logic [63:0]   wl_addr;
  logic [511:0]  wl_data;

  snap_dma #(.SLOT_W(SLOT_W), .CH_W(CH_W), .DMAX(DMAX), .SQ_AW(SQ_AW)) u_dma (
    .clk, .rst,
    .snap_valid, .snap_slot, .snap_odd, .snap_sec, .snap_ch, .snap_seq, .snap_op, .snap_stale, .snap_ts,
    .snap_nb, .snap_na, .snap_bid_price, .snap_bid_qty, .snap_bid_cnt, .snap_ask_price, .snap_ask_qty,
    .snap_ask_cnt, .now_ns,
    .cfg_enable(cfg_snap_enable), .cfg_base(cfg_ring_base), .cfg_ring_log2, .host_consumed,
    .wl_valid, .wl_ready, .wl_addr, .wl_data,
    .rec_started, .rec_written, .cnt_dropped(snap_dropped), .fifo_high(snap_fifo_high), .almost_full(snap_hold),
    .idle(snap_idle));

  axi_line_writer #(.DW(DW), .MAX_OUT(MAX_OUT)) u_wr (
    .clk, .rst, .wl_valid, .wl_ready, .wl_addr, .wl_data,
    .m_awvalid, .m_awready, .m_awaddr, .m_awlen, .m_awsize, .m_awburst,
    .m_wvalid, .m_wready, .m_wdata, .m_wstrb, .m_wlast, .m_bvalid, .m_bready, .m_bresp,
    .cnt_lines(axi_lines), .cnt_errors(axi_errors), .idle(axi_idle));

endmodule
