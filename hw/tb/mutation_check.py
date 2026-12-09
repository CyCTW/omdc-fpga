#!/usr/bin/env python3
"""Checks the RTL testbenches themselves: plants one bug at a time in hw/rtl/,
rebuilds the testbench of that file (book_engine.sv: tb_book_engine,
order_table.sv: tb_order_table, omdc_recovery.sv: tb_omdc_recovery,
omdc_top.sv: tb_omdc_top, snap_dma.sv: tb_snap_dma, axi_line_writer.sv:
tb_axi_line_writer_128, omdc_regs.sv / omdc_system.sv / frame_inject.sv:
tb_omdc_system,
price_ladder.sv: tb_price_ladder_small, rx_cdc.sv: tb_rx_cdc, xgmii_rx.sv:
tb_xgmii_rx, xgmii_gear.sv: tb_xgmii64_rx, the front end:
tb_omdc_frontend) and expects
`<tb> --quick` to fail.

    python3 hw/tb/mutation_check.py [build-dir] [frontend|book|table|rec|top|dma|sys|lad|cdc|xgmii]   (default: build, all)

The RTL sources are restored (and the testbench rebuilt) afterwards, also on
Ctrl-C. Every mutation must keep the RTL lint-clean (-Wall), otherwise the
build fails and the mutation is reported as "build failed", not as caught.
"""
import os
import pathlib
import re
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
RTL = ROOT / "hw" / "rtl"

# (description, file, original text, mutated text)
MUTATIONS = [
    ("partial overlap skips one message too few", "omdc_arbiter.sv",
     "start_stream(8'(eff_next - h_sn));", "start_stream(8'(eff_next - h_sn - 32'd1));"),
    ("held copy replaced only by one with 2+ more messages", "omdc_arbiter.sv",
     "key_ge   <= key_cnt >= h_mc;", "key_ge   <= key_cnt + 8'd1 >= h_mc;"),
    ("event queue full flag set one entry early", "omdc_top.sv",
     "q_full  <= push && q_count == (EVQ_AW+1)'(EVQ - 1);", "q_full  <= push && q_count == (EVQ_AW+1)'(EVQ - 2);"),
    ("event queue empty flag never set by a pop", "omdc_top.sv",
     "q_empty <= pop && q_count == (EVQ_AW+1)'(1);", "q_empty <= 1'b0;"),
    ("ladder: unchanged L0 word flag inverted", "price_ladder.sv",
     "u_same <= u_bit == nz;", "u_same <= u_bit != nz;"),
    ("ladder: L0 word nonzero flag ignores the other bits", "price_ladder.sv",
     "u_l0n_nz <= nz || (u_l0 & ~b) != 64'd0;", "u_l0n_nz <= nz;"),
    ("decoder: short check for a 28-byte type off by one", "omdc_decode.sv",
     "i_size[5:0] < 6'd28", "i_size[5:0] < 6'd27"),
    ("FIFO: precomputed avail for one pop shifted by one", "pkt_fifo.sv",
     "3'd1: av_n[k] = f_gt[k + 1];", "3'd1: av_n[k] = f_gt[k + 2];"),
    ("FIFO: a pop of four lost from the lagging read pointer", "pkt_fifo.sv",
     "rp <= rp + (AW+1)'(rq);", "rp <= rp + (AW+1)'(rq[1:0]);"),
    ("FIFO: pending pop kept across a frame drop", "pkt_fifo.sv",
     "        rq <= '0;\n        frp <= frp + 6'd1;", "        frp <= frp + 6'd1;"),
    ("FIFO: popped frame end never counted", "pkt_fifo.sv",
     "frp <= frp + 6'(fq);", "frp <= frp;"),
    ("ladder: L1 bit read from the neighbouring tick group", "price_ladder.sv",
     "l1_grp[32'(c.tick[TB-1:6]) % BGW]", "l1_grp[(32'(c.tick[TB-1:6]) + 1) % BGW]"),
    ("FIFO: a last word popped as the fourth is missed", "pkt_fifo.sv",
     "if (p < 4) any = any ||", "if (p < 3) any = any ||"),
    ("arbiter: registered wl < 8 not updated by a skip", "omdc_arbiter.sv",
     "wl_small <= wl_less_small[skip_n];", "wl_small <= wl_less_small[1];"),
    ("arbiter: header end ignores the last flag", "omdc_arbiter.sv",
     "hdr_end = in_heads[34*k + 32] || 3'(k + 1) == hdr_rem;", "hdr_end = 3'(k + 1) == hdr_rem;"),
    ("arbiter: packet length check of the other port", "omdc_arbiter.sv",
     "pick_bad  <= pick_sel_c ? meta_len_1 < 16'd16", "pick_bad  <= pick_sel_c ? meta_len_0 < 16'd16"),
    ("arbiter: words after the header not less the header", "omdc_arbiter.sv",
     "wl_hdr <= nw - {12'd0, nhdr};", "wl_hdr <= nw - {12'd0, nhdr[2:1], 1'b0};"),
    ("recovery: next event over an output not yet taken", "omdc_recovery.sv",
     "  wire ofree = !out_valid;", "  wire ofree = !out_valid || out_ready || out_op[0];"),
    ("arbiter: scan conclusive while the clock moves", "omdc_arbiter.sv",
     "(!ns_mv && due_now == now)", "(due_now == now)"),
    ("arbiter: clock-moved flag misses a clock load", "omdc_arbiter.sv",
     "ns_mv <= now_ns != ns || tl;", "ns_mv <= now_ns != ns;"),
    ("arbiter: clean scan kept as the clock moves", "omdc_arbiter.sv",
     "else if (ns_mv && any_hole) scan_clean <= 1'b0;", "else if (1'b0 && any_hole) scan_clean <= 1'b0;"),
    ("recovery: refresh and real-time pair lookups swapped", "omdc_recovery.sv",
     "e_m <= {in_rp_hit, in_rp, in_tp_hit, in_tp};", "e_m <= {in_tp_hit, in_tp, in_rp_hit, in_rp};"),
    ("book engine: ready flag kept while an order event runs", "book_engine.sv",
     "OP_ADD, OP_ADD_ODD, OP_MODIFY, OP_DELETE, OP_DELETE_ODD: leave_idle(S_SEC);",
     "OP_ADD, OP_ADD_ODD, OP_MODIFY, OP_DELETE, OP_DELETE_ODD: state <= S_SEC;"),
    ("registered wi >= fw set one word late", "omdc_arbiter.sv",
     "if (wi == fw_m1) wi_ge_fw <= 1'b1;", "if (wi == fw) wi_ge_fw <= 1'b1;"),
    # (Equivalent, so not listed: a tie going to the higher slot -- a channel
    # never holds two slots with one sequence number; the skip countdown off
    # by one -- wl reaches 0 on the word with the last flag; the held-copy
    # compare's settle condition without key_ok -- nothing writes while
    # S_DECIDE stalls.)
    ("4-way minimum: fourth candidate never wins", "omdc_arbiter.sv",
     "c_mn[n] = win[1] ? x[1] : win[2] ? x[2] : win[3] ? x[3] : x[0];", "c_mn[n] = win[1] ? x[1] : win[2] ? x[2] : x[0];"),
    ("4-way minimum: an invalid candidate can lose to nobody", "omdc_arbiter.sv",
     "if (j < i) win[i] = win[i] && (!x[j].v || !le[j][i]);", "if (j < i) win[i] = win[i] && !le[j][i];"),
    ("heartbeat placeholder replayed as data", "omdc_arbiter.sv",
     "if (srch_min_cnt == 8'd0) begin", "if (srch_min_cnt == 8'd0 && 1'b0) begin"),
    ("gap cause: heartbeat not reported", "omdc_arbiter.sv",
     "              tok_cause <= GAP_HEARTBEAT;", "              tok_cause <= gap_cause;"),
    ("no drain after an in-order packet", "omdc_arbiter.sv",
     "              if (srch_any) begin\n                drain_now <= p_ts;",
     "              if (1'b0) begin\n                drain_now <= p_ts;"),
    ("hold timeout 1 us late", "omdc_arbiter.sv",
     "due_age[c] >= cfg_hold_ns", "due_age[c] >= cfg_hold_ns + 64'd1000"),
    ("slot search result used one cycle early", "omdc_arbiter.sv",
     "localparam int SRCH_LAT = (LV + 1) / 2 + 2;", "localparam int SRCH_LAT = (LV + 1) / 2 + 1;"),
    ("expiry flags used while stale", "omdc_arbiter.sv",
     "wire             due_ok = d_wait == 2'd0;", "wire             due_ok = d_wait != 2'd2;"),
    ("slot search: held packets miscounted", "omdc_arbiter.sv",
     "c_cnt[n] = g_lvl[l-1].o_cnt[2*n] + g_lvl[l-1].o_cnt[2*n+1];",
     "c_cnt[n] = g_lvl[l-1].o_cnt[2*n] | g_lvl[l-1].o_cnt[2*n+1];"),
    ("ports served in fixed order (not oldest first)", "omdc_arbiter.sv",
     "meta_empty[0] || (!meta_empty[1] && meta_ts_1 < meta_ts_0)", "meta_empty[0]"),
    ("frame drop discards one word of the next frame", "pkt_fifo.sv",
     "wire [AW:0] fend_p = fmem[frp[4:0]];", "wire [AW:0] fend_p = fmem[frp[4:0]] + 1'b1;"),
    ("splitter drops the first message after a skip of 1", "omdc_split.sv",
     "emit_ok1 <= tok_skip <= 8'd1;", "emit_ok1 <= tok_skip == 8'd0;"),
    ("splitter drops the first message after a skip of 2+", "omdc_split.sv",
     "{1'b0, mi} + 9'd2 >= {1'b0, c_skip}", "{1'b0, mi} + 9'd2 > {1'b0, c_skip}"),
    ("splitter: a message ending exactly at PktSize is malformed", "omdc_split.sv",
     "{1'b0, size_k[k]} > room[k]", "{1'b0, size_k[k]} >= room[k]"),
    # (MsgSize < 4 straddling a word now only changes when MALFORMED is sent:
    # such a message cannot satisfy end1, the packet goes bad at its end.)
    ("splitter: straddling MsgSize ends without its high byte", "omdc_split.sv",
     "wire        end1    = ph == 2'd1 && b[0] == 8'd0 &&", "wire        end1    = ph == 2'd1 &&"),
    ("splitter: straddling 5-byte message ends one byte early", "omdc_split.sv",
     "(size_lo == 8'd5 && nb == 3'd4)", "(size_lo == 8'd5 && nb >= 3'd3)"),
    ("splitter: a 4-byte message at a word start is not emitted", "omdc_split.sv",
     "nb == 3'd4 && size_k[0] == 16'd4;", "nb == 3'd4 && size_k[0] == 16'd4 && 1'b0;"),
    ("packet FIFO: bank row advanced one word late", "pkt_fifo.sv",
     "< 3'(fill) ? bra[b] + 1'b1 : bra[b];", "<= 3'(fill) ? bra[b] + 1'b1 : bra[b];"),
    ("packet FIFO: new words placed over the buffered ones", "pkt_fifo.sv",
     "else ob_w[i] = brd[2'(rpm[1:0] + 2'(i) - oc[1:0])];", "else ob_w[i] = brd[2'(rpm[1:0] + 2'(i))];"),
    ("packet FIFO: refill beyond the buffer's free space", "pkt_fifo.sv",
     "wire [3:0]  fill  = {1'b0, m4} < room8 ? {1'b0, m4} : room8;", "wire [3:0]  fill  = {1'b0, m4};"),
    ("packet FIFO: frame drop keeps the buffered words", "pkt_fifo.sv",
     "        oc <= '0;\n        avail <= '0;", "        avail <= '0;"),
    ("Add Order price read one byte off", "omdc_decode.sv",
     "OP_ADD;\n              ev_sec <= le32(a_buf, 4);\n              ev_id <= le64(a_buf, 8);\n"
     "              ev_price <= le32(a_buf, 16);",
     "OP_ADD;\n              ev_sec <= le32(a_buf, 4);\n              ev_id <= le64(a_buf, 8);\n"
     "              ev_price <= le32(a_buf, 17);"),
    ("decoder: short messages not filtered", "omdc_decode.sv",
     "wire               a_short = (a_lt & a_cls) != '0;", "wire               a_short = 1'b0;"),
    ("UDP payload: 2-byte tail treated as a full word", "eth_udp_rx.sv",
     "short_last <= (udp_len_now[1:0] == 2'd1) || (udp_len_now[1:0] == 2'd2);",
     "short_last <= (udp_len_now[1:0] == 2'd1);"),
    ("VLAN tag: payload offset not shifted", "eth_udp_rx.sv",
     "&& w + 16'd1 >= 16'd4) ? w : w + 16'd1;", "&& 1'b0) ? w : w + 16'd1;"),
    ("UDP payload: short final word one beat early", "eth_udp_rx.sv",
     "l_one <= left == 16'd2;", "l_one <= left == 16'd1;"),
    ("channel table: UDP port not compared", "eth_udp_rx.sv",
     "pm[i] <= ipm[i] && tport[i] == port_now;", "pm[i] <= ipm[i];"),
    ("splitter: bytes left taken for a message at byte 0", "omdc_split.sv",
     "rem_n = rem_k[s[1:0]];", "rem_n = rem_k[0];"),
    ("arbiter: drain compares with the expected seq before the gap moved it", "omdc_arbiter.sv",
     "s_wait <= 3'd2;   // cn_q and the flags follow", "s_wait <= 3'd0;"),
    # book engine
    ("insert: tie goes to table 2", "book_engine.sv",
     "if (occ1_q < occ0_q) begin", "if (occ1_q <= occ0_q) begin"),
    ("insert: highest free way", "book_engine.sv",
     "for (int w = 3; w >= 0; w--)\n      if (!lv[w]) r = 2'(w);",
     "for (int w = 0; w < 4; w++)\n      if (!lv[w]) r = 2'(w);"),
    ("kick counter steps by 3", "book_engine.sv",
     "kick_ctr <= kick_ctr + 32'd1;", "kick_ctr <= kick_ctr + 32'd3;"),
    ("one kick fewer before the stash", "book_engine.sv",
     "kn == 5'(MAXKICK)", "kn == 5'(MAXKICK - 1)"),
    ("hash: OrderId bytes take the wrong tables", "book_engine.sv",
     "h = h ^ KEY_HASH_T[j][id[8*j +: 8]];", "h = h ^ KEY_HASH_T[7 - j][id[8*j +: 8]];"),
    ("hash without the odd-lot bit", "book_engine.sv",
     "b = 16'({s, odd});", "b = 16'({s, 1'b0});"),
    ("stash not drained on delete", "book_engine.sv",
     "if (del && (hit_t[0] ? dr1_ok : dr0_ok)) begin", "if (del && (hit_t[0] ? dr1_ok : dr0_ok) && e_op != OP_DELETE) begin"),
    ("stash drain to table 1 skips entry 0", "book_engine.sv",
     "d0oh <= low1_st(dv0);", "d0oh <= low1_st(dv0 & ~NSTASH'(1));"),
    ("price band: upper edge excluded", "book_engine.sv",
     "$signed(e_price) <= $signed(band_upper[tab][b])", "$signed(e_price) < $signed(band_upper[tab][b])"),
    ("tick 2^TB accepted", "book_engine.sv",
     "pr_t2 < (32'd1 << TB)", "pr_t2 <= (32'd1 << TB)"),
    ("price -> tick result used one cycle early", "book_engine.sv",
     "localparam int PR_DONE = 9;", "localparam int PR_DONE = 8;"),
    ("tick -> price result used one cycle early", "book_engine.sv",
     "localparam int PV_DONE = 7;", "localparam int PV_DONE = 6;"),
    ("code >= 2^17 aliases a subscribed one", "book_engine.sv",
     "in_sec[31:17] != 15'd0", "in_sec[31:17] > 15'd1"),
    ("Modify/Delete use the event's side", "book_engine.sv",
     "lv_side <= hit_e.side;", "lv_side <= e_offer;"),
    ("Modify to non-zero drops the order count", "book_engine.sv",
     "lv_dc_sub <= del ? 20'd1 : 20'd0;", "lv_dc_sub <= 20'd1;"),
    ("market order put on a level", "book_engine.sv",
     "lv_go <= !e_mkt;", "lv_go <= 1'b1;"),
    ("refill only when the cache side is empty", "book_engine.sv",
     "ca_refill_c = found && gone && ca_full;", "ca_refill_c = found && gone && cs_q.n == 4'd1;"),
    # book engine with the external ladder
    ("level's old value not taken from the cache", "book_engine.sv",
     "oq = oq | (cur_side.e[i].qty & {44{lv_hit[i]}});", "oq = '0;"),
    ("level update does not wait for the ladder", "book_engine.sv",
     "S_LVL4: if (lad_ready) begin", "S_LVL4: if (1'b1) begin"),
    ("refill query starts at the best cached level", "book_engine.sv",
     "cur_side.e[4'(cur_side.n - 4'd1)].tick", "cur_side.e[0].tick"),
    ("book clear does not wait for the ladder", "book_engine.sv",
     "S_MB3: if (lad_ready) mb_next();", "S_MB3: mb_next();"),
    ("absolute ladder update for a level outside the top N", "book_engine.sv",
     "lv_known <= cur_side.n < depth || ", "lv_known <= 1'b1 || "),
    ("idle ignores the ladder's outstanding writes", "book_engine.sv",
     "assign idle = state == S_IDLE && lad_idle;", "assign idle = state == S_IDLE;"),
    # external price ladder
    ("ladder: L1 bit kept when its L0 word empties", "price_ladder.sv",
     "r[c.tick[TB-1:6]] = u_l0n_nz;", "r[c.tick[TB-1:6]] = 1'b1;"),
    ("ladder: query searches the start tick too (bids)", "price_ladder.sv",
     "(q_bid ? 6'(i) < c.tick[5:0]", "(q_bid ? 6'(i) <= c.tick[5:0]"),
    ("ladder: query searches the start L0 word too (asks)", "price_ladder.sv",
     "WI_W'(i) > c.tick[TB-1:6]));", "WI_W'(i) >= c.tick[TB-1:6]));"),
    ("ladder: clear leaves the ask L1 row", "price_ladder.sv",
     "        E_CLR2: begin\n          l1_we <= 1'b1;", "        E_CLR2: begin\n          l1_we <= 1'b0;"),
    ("ladder: entry with writes outstanding replaced", "price_ladder.sv",
     "elig[i] = c_wn[i] == '0 && ", "elig[i] = 1'b1 && "),
    ("ladder: held L0 entry replaced", "price_ladder.sv",
     "elig[i] = c_wn[i] == '0 && !(pin_v && pin_e == CI_W'(i));", "elig[i] = c_wn[i] == '0;"),
    ("ladder: absolute update added to the old value", "price_ladder.sv",
     "o = u_bit && !c.abs ? acc_d : 64'd0;", "o = u_bit ? acc_d : 64'd0;"),
    ("ladder: write queue overrun", "price_ladder.sv",
     "wq_wp - wq_bp != (WQ_W+1)'(MAXW);", "wq_wp - wq_bp != (WQ_W+1)'(MAXW + 1);"),
    ("ladder: L1 write and the next command's read collide", "price_ladder.sv",
     "E_IDLE: if (!q_empty && !l1_we) begin", "E_IDLE: if (!q_empty) begin"),
    ("ladder: W before the write's data", "price_ladder.sv",
     "assign m_wdata = wq_d[wi];", "assign m_wdata = wq_d[wq_wp[WQ_W-1:0]];"),
    ("ladder: cache data not updated by the put", "price_ladder.sv",
     "    if (put_v) c_dat[put_e] <= put_d;\n", ""),
    ("stale flag written to the neighbouring book of its word", "book_engine.sv",
     "stale_mem[32'(book) >> SB][book[SB-1:0]] <= stale_new;", "stale_mem[32'(book) >> SB][book[SB-1:0] ^ SB'(1)] <= stale_new;"),
    ("stale flag read from the word's first book", "book_engine.sv",
     "stale_rd = stale_w[stale_b];", "stale_rd = stale_w[0];"),
    ("clear: no snapshot for a stale empty book", "book_engine.sv",
     "cache_rd.ask.n != 4'd0 || stale_rd) && !quiet[mb_ch];", "cache_rd.ask.n != 4'd0) && !quiet[mb_ch];"),
    ("stale mark republishes stale books", "book_engine.sv",
     "snap_valid <= !stale_rd && !quiet[mb_ch];", "snap_valid <= (!stale_rd || mb_book[0]) && !quiet[mb_ch];"),
    ("clear does not step the generation", "book_engine.sv",
     "g = mb_gen + 1'b1;", "g = mb_gen + GEN_W'(mb_book[0]);"),
    ("an entry of an old generation counts as live", "book_engine.sv",
     "wlive[k] = x.valid && x.gen == wg[k];", "wlive[k] = x.valid && (x.gen == wg[k] || x.slot[0]);"),
    ("a cleared slot's stash entries stay live", "book_engine.sv",
     "st_live[i] <= st_e[i].valid && st_e[i].gen == g;", "st_live[i] <= st_live[i];"),
    ("RECOVERY begin does not quiet the channel", "book_engine.sv",
     "if (mb_quiet) quiet[e_ch] <= 1'b1;", "if (mb_quiet) quiet[e_ch] <= 1'b0;"),
    ("RECOVERY live does not end the quiet", "book_engine.sv",
     "REC_LIVE) quiet[in_ch] <= 1'b0;", "REC_LIVE) quiet[in_ch] <= 1'b1;"),
    ("quiet channel still publishes order updates", "book_engine.sv",
     "(chg || stale_new != stale_old) && !quiet[s_ch];",
     "(chg || stale_new != stale_old);"),
    ("a level updated to the same quantity republished", "book_engine.sv",
     "(found && (ca_eq & ~ca_same) != '0);", "found;"),
    ("RECOVERY live publishes only valid books", "book_engine.sv",
     "mb_sec, cache_rd, stale_rd);\n            snap_valid <= 1'b1;",
     "mb_sec, cache_rd, stale_rd);\n            snap_valid <= !stale_rd;"),
    ("key match ignores the slot", "book_engine.sv",
     "mk[k] <= x.valid && x.slot == slot && x.odd", "mk[k] <= x.valid && x.odd"),
    ("security table read used one cycle early", "book_engine.sv",
     "sec_late <= !in_wait;", "sec_late <= 1'b0;"),
    ("book walk: odd book decided by the next slot", "book_engine.sv",
     "if (mb_book[0] ? mb_pick : pk_next) state <= S_MB2;", "if (pk_next) state <= S_MB2;"),
    ("bucket read one cycle short", "book_engine.sv",
     "end else if (rd_wait == LW'(TBL_LAT - 1)) begin\n            state <= S_LOOK;",
     "end else if (rd_wait == LW'(TBL_LAT - 2)) begin\n            state <= S_LOOK;"),
    ("kick read one cycle short", "book_engine.sv",
     "if (rd_wait == LW'(TBL_LAT - 1)) state <= S_KG;", "if (rd_wait == LW'(TBL_LAT - 2)) state <= S_KG;"),
    ("order table: write bypasses the input pipeline", "order_table.sv",
     "if (p_we[LAT-1]) mem[p_wa[LAT-1]] <= p_wd[LAT-1];",
     "if (p_we[LAT-2]) mem[p_wa[LAT-2]] <= p_wd[LAT-2];"),
    ("order table: read one stage short", "order_table.sv",
     "rd <= mem[p_ra[LAT-1]];", "rd <= mem[p_ra[LAT-2]];"),
    # refresh recovery
    ("usable: snapshot must reach the buffer start exactly", "omdc_recovery.sv",
     "p_front[i] <= e.aux + 32'd1", "p_front[i] <= e.aux"),
    ("min_sync off by one", "omdc_recovery.sv",
     "e.aux >= p_min[i]", "e.aux + 32'd1 >= p_min[i]"),
    ("replay keeps the event at LastSeqNum", "omdc_recovery.sv",
     "rd2_old <= rd_q.seq <= rlast;", "rd2_old <= rd_q.seq < rlast;"),
    ("RECOVERY live carries LastSeqNum, not the last replayed", "omdc_recovery.sv",
     "rec(p_rt[cp], REC_LIVE, rseq, e.ts)", "rec(p_rt[cp], REC_LIVE, rlast, e.ts)"),
    ("buffer full one event early", "omdc_recovery.sv",
     "end else if (p_cnt[cp] == (BUF_AW+1)'(CAP)) begin", "end else if (p_cnt[cp] == (BUF_AW+1)'(CAP - 1)) begin"),
    ("gap while recovering keeps the buffer", "omdc_recovery.sv",
     "              p_cnt[cp] <= '0;\n              p_min[cp] <= max32(p_min[cp], e.sec);",
     "              p_min[cp] <= max32(p_min[cp], e.sec);"),
    ("DR status 1 does not break a snapshot", "omdc_recovery.sv",
     "for (int i = 0; i < NREC; i++) p_coll[i] <= 1'b0;", "for (int i = 0; i < NREC; i++) p_coll[i] <= p_coll[i];"),
    ("DR status 2 begins only pair 0", "omdc_recovery.sv",
     "if (di == PW'(NREC - 1)) state <= S_IDLE;", "if (di == PW'(NREC - 1) || 1'b1) state <= S_IDLE;"),
    ("late join on a Sequence Reset", "omdc_recovery.sv",
     "if (!is_sreset && cfg_late_join) begin", "if (cfg_late_join) begin"),
    ("snapshot orders keep the refresh channel", "omdc_recovery.sv",
     "ob.ch <= p_rt[rp];", "ob.ch <= e.ch;"),
    ("refresh events applied while live", "omdc_recovery.sv",
     "if (p_live[rp]) begin", "if (p_live[rp] && e.op == OP_REFRESH_END) begin"),
    ("Sequence Reset during recovery: no RECOVERY live", "omdc_recovery.sv",
     "state <= S_SLIVE;", "state <= S_IDLE;"),
    # integration
    ("event FIFO filters out gaps", "omdc_top.sv",
     "ev_op == OP_REFRESH_END || ev_op == OP_GAP ||", "ev_op == OP_REFRESH_END ||"),
    ("event FIFO filters out Refresh Complete", "omdc_top.sv",
     "ev_op == OP_REFRESH_END || ev_op == OP_GAP ||", "ev_op == OP_GAP ||"),
    ("a drop is not remembered (no marker)", "omdc_top.sv",
     "        lost <= 1'b1;\n", "        lost <= lost;\n"),
    ("marker carries DR status 1 (clear) instead of 2", "omdc_top.sv",
     "marker = '{op: OP_DR, ch: '1, aux: 32'd2", "marker = '{op: OP_DR, ch: '1, aux: 32'd1"),
    # snapshot records -> host ring
    ("records: dropped-before flag never set", "snap_dma.sv",
     "pend_lost <= 1'b1;", "pend_lost <= pend_lost;"),
    ("records: cumulative drop count one high", "snap_dma.sv",
     "lost: pend_lost, dropped: cnt_dropped}", "lost: pend_lost, dropped: cnt_dropped + 32'd1}"),
    ("record FIFO full one entry early", "snap_dma.sv",
     "q_full  = q_count == (SQ_AW+1)'(SQ);", "q_full  = q_count == (SQ_AW+1)'(SQ - 1);"),
    ("ring: writes a record the host has not consumed", "snap_dma.sv",
     "rec_started - host_consumed <= ring_mask;", "rec_started - host_consumed <= ring_mask + 32'd1;"),
    ("ring: index not wrapped", "snap_dma.sv",
     "if (nxt_slot == ring_mask) begin", "if (nxt_slot == ring_mask + 32'd1) begin"),
    ("records: lines of a record 8 bytes apart", "snap_dma.sv",
     "wl_addr <= rec_addr + {52'd0, 6'(line), 6'd0};", "wl_addr <= rec_addr + {55'd0, 6'(line), 3'd0};"),
    ("records: next record starts while the last line is stalled", "snap_dma.sv",
     "(!busy || (out_free && 32'(line) == L - 1))", "(!busy || 32'(line) == L - 1)"),
    ("records: levels past the count not zeroed", "snap_dma.sv",
     "return v ? {c, q, p} : 96'd0;", "return {c, q, p} | {95'd0, v & 1'b0};"),
    ("records: one level too many", "snap_dma.sv",
     "v = 4'(i) < (bid ? r.nb : r.na);", "v = 4'(i) <= (bid ? r.nb : r.na);"),
    ("records: stale and odd flags swapped", "snap_dma.sv",
     "{5'd0, cur.lost, cur.odd, cur.stale}", "{5'd0, cur.lost, cur.stale, cur.odd}"),
    ("records: tx_ts taken at the snapshot, not the write", "snap_dma.sv",
     "tx_ts <= now_ns;", "tx_ts <= q_mem[q_rp[SQ_AW-1:0]].ts;"),
    ("disable cuts the record being written", "snap_dma.sv",
     "off_rst  = !cfg_enable && !busy && !wl_valid;", "off_rst  = !cfg_enable;"),
    ("disable keeps the ring position", "snap_dma.sv",
     "      nxt_addr <= cfg_base;\n      nxt_slot <= '0;\n      ring_mask",
     "      nxt_slot <= '0;\n      ring_mask"),
    ("record FIFO: almost_full only when full", "snap_dma.sv",
     "almost_full <= q_count >= (SQ_AW+1)'(SQ - 2);", "almost_full <= q_count >= (SQ_AW+1)'(SQ);"),
    # snapshot backpressure in the book engine
    ("book walk ignores snap_hold", "book_engine.sv",
     "S_MB2: if (!snap_hold) begin", "S_MB2: if (1'b1) begin"),
    ("in_ready ignores snap_hold", "book_engine.sv",
     "assign in_ready = st_idle && !snap_hold;", "assign in_ready = st_idle;"),
    ("book walk: cache read not held while stopped", "book_engine.sv",
     "        cache_ra = mb_book;                  // held while snap_hold stops the walk in MB2\n", ""),
    # AXI4 line writer
    ("AXI writer: W before its AW handshake", "axi_line_writer.sv",
     "wire w_load        = w_free && wdp != awd;", "wire w_load        = w_free && wdp != awp;"),
    ("AXI writer: no limit on outstanding bursts", "axi_line_writer.sv",
     "aw_load       = aw_free && awp != wp && out_n != OW'(MAX_OUT);", "aw_load       = aw_free && awp != wp;"),
    ("AXI writer: line FIFO overrun", "axi_line_writer.sv",
     "assign wl_ready    = used != 3'd4;", "assign wl_ready    = used != 3'd5;"),
    ("AXI writer: WLAST on every beat", "axi_line_writer.sv",
     "m_wlast <= 32'(beat) == BEATS - 1;", "m_wlast <= 1'b1;"),
    ("AXI writer: error responses not counted", "axi_line_writer.sv",
     "if (m_bresp != 2'b00) cnt_errors", "if (m_bresp == 2'b11) cnt_errors"),
    # register file and system shell
    ("registers: channel table line from bit 17", "omdc_regs.sv",
     "tab_line <= wd[16];", "tab_line <= wd[17];"),
    ("registers: counter read ignores the group", "omdc_regs.sv",
     "grp_v[g] <= cnt(8 * g + 32'(r_a0[2:0]));", "grp_v[g] <= cnt(32'(r_a0[2:0]));"),
    ("registers: TIME_HI latches the low half", "omdc_regs.sv",
     "time_hi_sh <= now_ns[63:32];", "time_hi_sh <= now_ns[31:0];"),
    ("registers: band reciprocal bit 32 lost", "omdc_regs.sv",
     "cfg_band_recip <= {recip_hi[0], recip_lo};", "cfg_band_recip <= {1'b0, recip_lo};"),
    ("registers: recovery pair real-time channel from the refresh field", "omdc_regs.sv",
     "cfg_rec_rt <= wd[16 +: CH_W];", "cfg_rec_rt <= wd[8 +: CH_W];"),
    ("registers: slot channel from bits 20+", "omdc_regs.sv",
     "cfg_slot_ch <= slot_cfg[24 +: CH_W];", "cfg_slot_ch <= slot_cfg[20 +: CH_W];"),
    ("ns clock: fraction carry lost", "omdc_system.sv",
     "+ {63'd0, frac_sum[24]};", "+ {63'd0, 1'b0 & frac_sum[24]};"),
    ("clock load does not reach the arbiter", "omdc_system.sv",
     ".now_ns, .flush, .time_load,", ".now_ns, .flush, .time_load(1'b0),"),
    ("record FIFO does not hold the book engine", "omdc_system.sv",
     ".cfg_pause, .snap_hold, .cfg_depth,", ".cfg_pause, .snap_hold(1'b0), .cfg_depth,"),
    # frame injector
    ("injector: selection changes inside a MAC frame", "frame_inject.sv",
     "if (!mac_in_a && !mac_a_valid && !inj_in_a) sel[0] <= mode[0];", "sel[0] <= mode[0];"),
    ("injector: MAC beats not dropped in test mode", "frame_inject.sv",
     "assign a_valid = sel[0] ? ia : mac_a_valid;", "assign a_valid = sel[0] ? ia | mac_a_valid : mac_a_valid;"),
    ("injector: frame on both ports", "frame_inject.sv",
     "wire ia = o_v && !o_port;", "wire ia = o_v;"),
    ("injector: partial last word not played", "frame_inject.sv",
     "left <= (AW+1)'((len + (AW+3)'(3)) >> 2);", "left <= (AW+1)'(len >> 2);"),
    ("injector: MAC error flag lost", "frame_inject.sv",
     "o_err <= p_last && err;", "o_err <= 1'b0;"),
    ("injector: GO with length 0 taken", "frame_inject.sv",
     "wire go_ok = go && !busy && len != '0 &&", "wire go_ok = go && !busy &&"),
    ("injector: GO over 2 KiB taken", "frame_inject.sv",
     "len != '0 && len <= (AW+3)'(MAXB);", "len != '0;"),
    ("registers: injector buffer word address shifted", "omdc_regs.sv",
     "inj_buf_addr <= wa[8:0];", "inj_buf_addr <= wa[9:1];"),
    ("registers: INJ_STATUS shows the mode, not the selection", "omdc_regs.sv",
     "{26'd0, inj_sel, 3'd0, inj_busy}", "{26'd0, inj_mode, 3'd0, inj_busy}"),
    ("records: completion counter counts every line", "snap_dma.sv",
     "if (wl_valid && wl_ready && last_out) rec_written", "if (wl_valid && wl_ready) rec_written"),
    # MAC receive clock crossing
    ("CDC: full compares Gray pointers like binary", "rx_cdc.sv",
     "wire full = wgray == {~rg_s2[AW:AW-1], rg_s2[AW-2:0]};", "wire full = wgray == {~rg_s2[AW], rg_s2[AW-1:0]};"),
    ("CDC: write pointer not Gray coded", "rx_cdc.sv",
     "wgray <= wbin_n ^ (wbin_n >> 1);", "wgray <= wbin_n;"),
    ("CDC: cut frame not terminated", "rx_cdc.sv",
     "if (!drop && !owe) owe <= open;", "if (!drop && !owe) owe <= 1'b0;"),
    ("CDC: terminator without err", "rx_cdc.sv",
     "wd = {1'b1, 1'b1, 4'd0, 32'd0};", "wd = {1'b0, 1'b1, 4'd0, 32'd0};"),
    ("CDC: writing resumes inside the cut frame", "rx_cdc.sv",
     "          drop  <= !w_last;\n          if (w_last) init", "          drop  <= 1'b0;\n          if (w_last) init"),
    ("CDC: no discard after reset (mid-frame start)", "rx_cdc.sv",
     "      drop  <= 1'b1;", "      drop  <= 1'b0;"),
    ("CDC: beat beside the terminator not counted", "rx_cdc.sv",
     "          w_ovf <= 1'b1;", "          w_ovf <= 1'b0;"),
    ("CDC: discard after reset counted", "rx_cdc.sv",
     "w_ovf <= !init;", "w_ovf <= 1'b1;"),
    # Receive MAC (PCS/PMA-only Ethernet subsystem)
    ("XGMII: wrong FCS residue", "xgmii_rx.sv",
     "RESIDUE = 32'hDEBB_20E3", "RESIDUE = 32'hDEBB_20E2"),
    ("XGMII: wrong CRC polynomial", "xgmii_rx.sv",
     "32'hEDB8_8320", "32'hEDB8_8321"),
    ("XGMII: last bytes' keep one lane too wide", "xgmii_rx.sv",
     "m_keep  <= 4'((1 << k) - 1);", "m_keep  <= 4'((2 << k) - 1);"),
    ("XGMII: CRC over the whole /T/ word", "xgmii_rx.sv",
     "c[2] ? crc_n[2] : crc_n[3];", "c[2] ? crc_n[2] : crc_n[4];"),
    ("XGMII: /T/ in lane 0 checks the partial CRC", "xgmii_rx.sv",
     "t0    <= c[0];", "t0    <= 1'b0;"),
    ("XGMII: empty frame terminated", "xgmii_rx.sv",
     "fin     <= open || (is_t && k != 3'd0);", "fin     <= open || is_t;"),
    ("XGMII: control error not flagged", "xgmii_rx.sv",
     "fin_bad <= !is_t;", "fin_bad <= 1'b0;"),
    ("XGMII: SFD not checked", "xgmii_rx.sv",
     "st <= c == 4'd0 && d == SFD_W ? S_DATA : S_IDLE;", "st <= S_DATA;"),
    ("XGMII: preamble lanes of /S/ not checked", "xgmii_rx.sv",
     "wire       start_w = c == 4'b0001 && d == {PRE, PRE, PRE, XS};",
     "wire       start_w = c[0] && d[7:0] == XS && PRE != 8'd0;"),
    ("XGMII: new /S/ inside a frame does not start one", "xgmii_rx.sv",
     "st <= start_w ? S_SFD : S_IDLE;", "st <= S_IDLE;"),
    ("XGMII: last control lane taken as the first", "xgmii_rx.sv",
     "for (int i = 3; i >= 0; i--) if (c[i])", "for (int i = 0; i < 4; i++) if (c[i])"),
    ("XGMII: error in the first word counted as frame error", "xgmii_rx.sv",
     "if (!is_t && !open) drop_cnt", "if (!is_t) drop_cnt"),
    ("XGMII: en ignored", "xgmii_rx.sv",
     "    if (en) begin\n      unique case", "    if (1'b1) begin\n      unique case"),
    ("XGMII: open kept from the previous frame", "xgmii_rx.sv",
     "          open <= 1'b0;\n", "          open <= open;\n"),
    ("XGMII: every terminator counted as an error", "xgmii_rx.sv",
     "if (fcs_bad) err_cnt", "if (1'b1) err_cnt"),
    # 64-bit XGMII -> core clock half-words
    ("XGMII gear: a word every cycle (half 1 lost)", "xgmii_gear.sv",
     "wire         take   = !empty && (!have || half);", "wire         take   = !empty;"),
    ("XGMII gear: data halves swapped", "xgmii_gear.sv",
     "o_d   <= half ? word[63:32] : word[31:0];", "o_d   <= half ? word[31:0] : word[63:32];"),
    ("XGMII gear: control halves swapped", "xgmii_gear.sv",
     "o_c   <= half ? word[71:68] : word[67:64];", "o_c   <= half ? word[67:64] : word[71:68];"),
    ("XGMII gear: full compares Gray pointers like binary", "xgmii_gear.sv",
     "wire        full   = wgray == {~rg_s2[AW:AW-1], rg_s2[AW-2:0]};",
     "wire        full   = wgray == {~rg_s2[AW], rg_s2[AW-1:0]};"),
    ("XGMII gear: write pointer not Gray coded", "xgmii_gear.sv",
     "wgray <= wbin_n ^ (wbin_n >> 1);", "wgray <= wbin_n;"),
    ("XGMII gear: discarded words not reported", "xgmii_gear.sv",
     "w_ovf <= full;", "w_ovf <= 1'b0;"),
    ("XGMII gear: word sent again", "xgmii_gear.sv",
     "if (half) have <= 1'b0;", "if (1'b0) have <= 1'b0;"),
]

TB_OF = {"book_engine.sv": "tb_book_engine", "order_table.sv": "tb_order_table", "omdc_recovery.sv": "tb_omdc_recovery", "omdc_top.sv": "tb_omdc_top",
         "snap_dma.sv": "tb_snap_dma", "axi_line_writer.sv": "tb_axi_line_writer_128",
         "omdc_regs.sv": "tb_omdc_system", "omdc_system.sv": "tb_omdc_system", "frame_inject.sv": "tb_omdc_system",
         "price_ladder.sv": "tb_price_ladder_small", "rx_cdc.sv": "tb_rx_cdc",
         "xgmii_rx.sv": "tb_xgmii_rx", "xgmii_gear.sv": "tb_xgmii64_rx"}


def target(f):
    return TB_OF.get(f, "tb_omdc_frontend")


def build(bdir, tbname):
    tb = bdir / tbname
    if tb.exists():
        tb.unlink()
    subprocess.run(["cmake", "--build", str(bdir), "-j8", "--target", tbname],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return tb.exists()


def main():
    args = sys.argv[1:]
    only = args.pop() if args and args[-1] in ("frontend", "book", "table", "rec", "top", "dma", "sys", "lad", "cdc", "xgmii") else None
    bdir = (ROOT / (args[0] if args else "build")).resolve()
    want = {"frontend": {"tb_omdc_frontend"}, "book": {"tb_book_engine"}, "table": {"tb_order_table"},
            "rec": {"tb_omdc_recovery"}, "top": {"tb_omdc_top"},
            "dma": {"tb_snap_dma", "tb_axi_line_writer_128"}, "sys": {"tb_omdc_system"}, "lad": {"tb_price_ladder_small"},
            "cdc": {"tb_rx_cdc"}, "xgmii": {"tb_xgmii_rx", "tb_xgmii64_rx"}}.get(only)
    muts = [m for m in MUTATIONS if want is None or target(m[1]) in want]
    flt = os.environ.get("MUT_FILTER")   # e.g. MUT_FILTER="refill|hash" to rerun a few
    if flt:
        muts = [m for m in muts if re.search(flt, m[0])]
    originals = {f: (RTL / f).read_text() for f in {m[1] for m in muts}}
    survived = 0
    try:
        for desc, f, a, b in muts:
            src = originals[f]
            if src.count(a) != 1:
                print(f"  {desc:55s} pattern not found once in {f}")
                survived += 1
                continue
            # A mutant may leave a signal unused; that lint warning is not the point.
            mutant = src.replace(a, b).replace("verilator lint_on UNUSEDSIGNAL", "verilator lint_off UNUSEDSIGNAL")
            (RTL / f).write_text("/* verilator lint_off UNUSEDSIGNAL */\n" + mutant)
            tbname = target(f)
            if not build(bdir, tbname):
                verdict = "build failed"
                survived += 1
            else:
                try:
                    r = subprocess.run([str(bdir / tbname), "--quick"], stdout=subprocess.DEVNULL,
                                       stderr=subprocess.DEVNULL, timeout=600)
                    verdict = "caught" if r.returncode != 0 else "SURVIVED"
                except subprocess.TimeoutExpired:
                    verdict = "caught (testbench timed out)"
                survived += verdict == "SURVIVED"
            print(f"  {desc:55s} {verdict}", flush=True)
            (RTL / f).write_text(src)
    finally:
        for f, src in originals.items():
            (RTL / f).write_text(src)
        for tbname in {target(f) for f in originals}:
            build(bdir, tbname)
    print("all mutations caught" if survived == 0 else f"{survived} mutation(s) not caught")
    return 1 if survived else 0


if __name__ == "__main__":
    sys.exit(main())
