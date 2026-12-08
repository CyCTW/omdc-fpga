// OMD-C message splitter: arbiter tokens -> one message per output record.
//
// WORD tokens carry packet bytes 16..PktSize-1, four per cycle. The splitter
// walks MsgSize fields, gathers the first 32 bytes of each message aligned to
// byte 0 (every field of the order/trade messages lies there; longer messages
// are passed on with type and size only), and emits a message as soon as its
// last byte arrives (cut-through). Messages are at least 4 bytes, so at most
// one completes per word. Messages before `skip` (already delivered from the
// other line) are walked but not emitted; bytes after the last message are
// ignored.
//
// Structure errors (MsgSize < 4, a message crossing PktSize, fewer than
// MsgCount messages before the packet ends) stop the packet; the messages
// not delivered are reported once as MALFORMED [first, last], one cycle after
// the word that showed the error. GAP tokens pass through in order.
//
// Timing: the four bytes of a word are not walked one after another. Since a
// message has at least 4 bytes, a word holds at most the end of one message
// and the start of the next, both found from registered state (bytes left in
// the current message, packet bytes left) and the size field bytes, so the
// per-cycle logic is a few byte multiplexers and one 17-bit compare.
// o_buf bytes at and beyond o_size are unspecified (the decoder reads only
// fields inside the spec size of the type, which a shorter message never
// reaches).

module omdc_split #(
  parameter int CH_W = 4
) (
  input  logic              clk,
  input  logic              rst,
  input  logic              tok_valid,
  input  logic [1:0]        tok_kind,
  input  logic [CH_W-1:0]   tok_ch,
  input  logic              tok_line,
  input  logic [31:0]       tok_seq,
  input  logic [7:0]        tok_skip,
  input  logic [7:0]        tok_mc,
  input  logic [15:0]       tok_psize,
  input  logic [63:0]       tok_ts,
  input  logic [31:0]       tok_data,
  input  logic              tok_last,
  input  logic              tok_err,
  input  logic [31:0]       tok_gap_last,
  input  logic [1:0]        tok_cause,
  output logic [1:0]        o_kind,      // 0 none, 1 message, 2 gap, 3 malformed
  output logic [CH_W-1:0]   o_ch,
  output logic              o_line,
  output logic [63:0]       o_ts,
  output logic [31:0]       o_seq,       // message seq; gap / malformed: first
  output logic [31:0]       o_last,      // gap / malformed: last
  output logic [1:0]        o_cause,
  output logic [15:0]       o_size,
  output logic [255:0]      o_buf,       // message bytes 0..31, byte 0 in [7:0]
  output logic              idle
);
  localparam logic [1:0] TK_START = 2'd0, TK_WORD = 2'd1, TK_GAP = 2'd2;
  localparam logic [1:0] K_NONE = 2'd0, K_MSG = 2'd1, K_GAP = 2'd2, K_MALF = 2'd3;

  // packet context
  logic [CH_W-1:0] c_ch;
  logic            c_line;
  logic [63:0]     c_ts;
  logic [31:0]     c_base;
  logic [7:0]      c_skip, c_mc;
  // walk state
  logic [1:0]   ph;          // 0: next byte starts a message, 1: size low byte seen, 2: inside the body
  logic [16:0]  room [4];    // packet bytes from byte k of the next word: max(PktSize - p - k, 0)
  logic [15:0]  rem;         // ph 2: bytes of the message still to come
  logic [5:0]   moff;        // bytes of the message seen so far, saturated at 32
  logic [15:0]  msize;       // ph 2: MsgSize
  logic [7:0]   size_lo;     // ph 1
  logic [16:0]  mroom;       // ph 1: packet bytes from the message start
  logic [7:0]   mi;          // index of the message being gathered
  logic [31:0]  mseq;        // c_base + mi
  logic         emit_ok, emit_ok1;  // mi >= skip, mi + 1 >= skip
  logic         last_m, last_m1;    // mi + 1 == mc, mi + 2 == mc
  logic         done, bad;
  logic [255:0] buf_q;
  // MALFORMED: requested by the word that went bad, sent from registers
  logic         mf_req, mf_pend;
  logic [31:0]  mf_first, mf_last;

  // ---------------------------------------------------------------- one word
  wire        word = tok_valid && tok_kind == TK_WORD;
  logic [7:0] b [4];
  always_comb for (int k = 0; k < 4; k++) b[k] = tok_data[k*8 +: 8];
  logic [2:0] nb;            // bytes of the next word inside PktSize: min(room[0], 4)
  wire        live = word && !done && !bad;

  // The current message (ph 1 / 2) ends inside this word?
  wire [15:0] size1   = {b[0], size_lo};                      // ph 1: MsgSize completes with byte 0
  wire        bad1    = ph == 2'd1 && nb != 3'd0 && (size1 < 16'd4 || {1'b0, size1} > mroom);
  // Ends in this word (size1 - 1 <= nb, and not bad1): MsgSize is then 4 or 5,
  // so b[0] == 0 and size_lo is 4 or 5; and it fits the packet, because in
  // ph 1 mroom = room[0] + 1 >= nb + 1 (the size byte was the previous word's
  // last). No compare against mroom on this path: bad1 only sets the error.
  wire        end1    = ph == 2'd1 && b[0] == 8'd0 &&
                        ((size_lo == 8'd4 && nb >= 3'd3) || (size_lo == 8'd5 && nb == 3'd4));
  wire        end2    = ph == 2'd2 && rem[15:3] == '0 && rem[2:0] <= nb;
  wire        end_old = live && (end1 || end2);
  // Where the next message starts in this word (if it does): from registers
  // only (when end1, size1 - 1 is 3 or 4, so its low bits are size_lo's - 1).
  logic [2:0] s;
  always_comb begin
    case (ph)
      2'd0:    s = 3'd0;
      2'd1:    s = size_lo[2:0] - 3'd1;
      default: s = rem[2:0];
    endcase
  end
  // (In ph 1 a start needs end1, which excludes bad1.)
  wire        start_new = live && (ph == 2'd0 || end_old) && !(end_old && last_m) && s < nb;
  wire [2:0]  nn = nb - s;                                   // bytes of the new message in this word
  // The new message's size field and its checks for each start byte k, in
  // parallel with s; s then selects.
  logic [15:0] size_k [4];
  logic        bad_k [4];
  logic [15:0] rem_k [4];    // bytes still to come after this word
  always_comb
    for (int k = 0; k < 4; k++) begin
      size_k[k] = {b[2'(k + 1)], b[k]};
      bad_k[k] = size_k[k] < 16'd4 || {1'b0, size_k[k]} > room[k];
      rem_k[k] = size_k[k] - {13'd0, 3'(nb - 3'(k))};
    end
  logic [7:0] bs0;
  logic [16:0] room_s;
  logic [15:0] size_n, rem_n;
  logic        bad_s;
  always_comb begin
    bs0 = b[s[1:0]];
    room_s = room[s[1:0]];
    size_n = size_k[s[1:0]];
    rem_n = rem_k[s[1:0]];
    bad_s = bad_k[s[1:0]];
  end
  wire        bad_n   = start_new && nn >= 3'd2 && bad_s;
  // a 4-byte message (nb == 4 means room[0] >= 4: it fits, bad_k[0] is 0)
  wire        end_new = start_new && ph == 2'd0 && nb == 3'd4 && size_k[0] == 16'd4;
  wire        endm    = end_old || end_new;
  wire        n_done  = done || (endm && last_m);
  wire        n_bad   = bad || (live && bad1) || bad_n || (word && (tok_last || tok_err) && !n_done);
  wire        emit    = endm && emit_ok;

  // Message bytes. The current message's bytes go to moff.., the new one's to 0..;
  // the finished message is emitted before the new one overwrites its bytes.
  logic [255:0] e_buf, n_buf;
  always_comb begin
    // Per buffer byte j: byte j - moff of the word, if that is 0..3.
    for (int j = 0; j < 32; j++) begin
      logic [5:0] d;
      d = 6'(j) - moff;
      e_buf[j*8 +: 8] = d < 6'd4 ? b[d[1:0]] : buf_q[j*8 +: 8];
    end
    n_buf = e_buf;
    if (start_new)
      for (int k = 0; k < 4; k++)
        if (k < 32'(nn)) n_buf[k*8 +: 8] = b[2'(32'(s) + k)];
  end
  wire [15:0] e_size = end_new ? 16'd4 : (ph == 2'd1 ? size1 : msize);

  always_ff @(posedge clk) begin
    if (rst) begin
      o_kind <= K_NONE;
      mf_req <= 1'b0;
      mf_pend <= 1'b0;
      done <= 1'b1;
      bad <= 1'b0;
    end else begin
      o_kind <= K_NONE;
      mf_req <= 1'b0;
      if (tok_valid && tok_kind == TK_START) begin
        c_ch <= tok_ch;
        c_line <= tok_line;
        c_ts <= tok_ts;
        c_base <= tok_seq;
        c_skip <= tok_skip;
        c_mc <= tok_mc;
        for (int k = 0; k < 4; k++)
          room[k] <= tok_psize >= 16'(16 + k) ? 17'(tok_psize) - 17'(16 + k) : 17'd0;
        nb <= tok_psize >= 16'd20 ? 3'd4 : tok_psize >= 16'd16 ? 3'(tok_psize - 16'd16) : 3'd0;
        ph <= 2'd0;
        moff <= '0;
        mi <= '0;
        mseq <= tok_seq;
        emit_ok <= tok_skip == 8'd0;
        emit_ok1 <= tok_skip <= 8'd1;
        last_m <= tok_mc == 8'd1;
        last_m1 <= tok_mc == 8'd2;
        done <= tok_mc == 8'd0;
        bad <= 1'b0;
      end else if (word) begin
        for (int k = 0; k < 4; k++) room[k] <= room[k] >= 17'd4 ? room[k] - 17'd4 : 17'd0;
        nb <= room[0] >= 17'd8 ? 3'd4 : room[0] >= 17'd4 ? 3'(room[0] - 17'd4) : 3'd0;
        buf_q <= n_buf;
        done <= n_done;
        bad <= n_bad;
        if (n_bad && !bad) mf_req <= 1'b1;
        if (endm) begin
          mi <= mi + 8'd1;
          mseq <= mseq + 32'd1;
          emit_ok <= emit_ok1;
          emit_ok1 <= emit_ok1 || {1'b0, mi} + 9'd2 >= {1'b0, c_skip};
          last_m <= last_m1;
          last_m1 <= {1'b0, mi} + 9'd3 == {1'b0, c_mc};
        end
        if (live) begin
          if (start_new) begin
            if (nn == 3'd1) begin
              ph <= 2'd1;
              size_lo <= bs0;
              mroom <= room_s;
              moff <= 6'd1;
            end else if (!end_new) begin
              ph <= 2'd2;
              msize <= size_n;
              rem <= rem_n;
              moff <= 6'(nn);
            end else begin
              ph <= 2'd0;
              moff <= '0;
            end
          end else if (endm) begin
            ph <= 2'd0;
            moff <= '0;
          end else if (ph == 2'd1 && nb != 3'd0) begin   // (bad1: the packet stops, ph is reset by START)
            ph <= 2'd2;
            msize <= size1;
            rem <= size1 - 16'd1 - 16'(nb);
            moff <= 6'd1 + 6'(nb);
          end else if (ph == 2'd2) begin
            rem <= rem - 16'(nb);
            moff <= moff + 6'(nb) > 6'd32 ? 6'd32 : moff + 6'(nb);
          end
        end
      end

      // MALFORMED [max(mi, skip), mc - 1] from the registers of the packet
      // (its next START is at least two cycles after the word that went bad).
      if (mf_req && (mi > c_skip ? mi : c_skip) < c_mc) begin
        mf_pend <= 1'b1;
        mf_first <= c_base + {24'd0, mi > c_skip ? mi : c_skip};
        mf_last <= c_base + {24'd0, c_mc} - 32'd1;
      end

      if (tok_valid && tok_kind == TK_GAP) begin
        o_kind <= K_GAP;
        o_ch <= tok_ch;
        o_seq <= tok_seq;
        o_last <= tok_gap_last;
        o_cause <= tok_cause;
      end else if (word && emit) begin
        o_kind <= K_MSG;
        o_ch <= c_ch;
        o_line <= c_line;
        o_ts <= c_ts;
        o_seq <= mseq;
        o_size <= e_size;
        o_buf <= end_new ? n_buf : e_buf;
      end else if (mf_pend && !mf_req) begin
        o_kind <= K_MALF;
        o_ch <= c_ch;
        o_line <= c_line;
        o_ts <= c_ts;
        o_seq <= mf_first;
        o_last <= mf_last;
        mf_pend <= 1'b0;
      end
    end
  end

  assign idle = !mf_pend && !mf_req;

endmodule
