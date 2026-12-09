// OMD-C message decoder: splitter records -> normalized events.
//
// Event fields by opcode (all others zero):
//   ADD         sec, id = OrderId, price, qty, side, aux = OrderType, aux64 = OrderBookPosition
//   MODIFY      sec, id, qty, side, aux64 = OrderBookPosition
//   DELETE      sec, id, side
//   ADD_ODD     sec, id, price, qty, side, aux = BrokerID
//   DELETE_ODD  sec, id, side, aux = BrokerID
//   TRADE       sec, id = TradeID, price, qty, aux = TrdType (raw 16 bits), aux64 = TradeTime
//   TRADE_CXL   sec, id = TradeID
//   SEQ_RESET   aux = NewSeqNo;  DR: aux = DRStatus;  REFRESH_END: aux = LastSeqNum
//   OTHER       type and size only
//   GAP         seq = first, sec = last lost sequence number, aux = cause
//   MALFORMED   seq = first, sec = last sequence number not delivered
// Every message event carries channel, line, seq, type, size and the packet's
// rx timestamp. A message shorter than the spec size of its type is counted
// and not emitted (omdc::dispatch_messages). Two stages: record -> event in
// 2 cycles.

module omdc_decode
  import omdc_pkg::*;
#(
  parameter int CH_W = 4
) (
  input  logic              clk,
  input  logic              rst,
  input  logic [1:0]        i_kind,
  input  logic [CH_W-1:0]   i_ch,
  input  logic              i_line,
  input  logic [63:0]       i_ts,
  input  logic [31:0]       i_seq,
  input  logic [31:0]       i_last,
  input  logic [1:0]        i_cause,
  input  logic [15:0]       i_size,
  input  logic [255:0]      i_buf,
  output logic              ev_valid,
  output logic [3:0]        ev_op,
  output logic [CH_W-1:0]   ev_ch,
  output logic              ev_line,
  output logic [31:0]       ev_seq,
  output logic [15:0]       ev_type,
  output logic [15:0]       ev_size,
  output logic [31:0]       ev_sec,
  output logic [63:0]       ev_id,
  output logic [31:0]       ev_price,
  output logic [31:0]       ev_qty,
  output logic [15:0]       ev_side,
  output logic [31:0]       ev_aux,
  output logic [63:0]       ev_aux64,
  output logic [63:0]       ev_ts,
  output logic [31:0]       cnt_messages,
  output logic [31:0]       cnt_short,
  output logic [31:0]       cnt_bad_side,
  output logic [31:0]       cnt_malformed_stream,
  output logic              busy
);
  localparam logic [1:0] K_MSG = 2'd1, K_GAP = 2'd2, K_MALF = 2'd3;

  // ---------------------------------------------------------------- stage A
  // The splitter's record plus what depends only on the type: a one-hot type,
  // the short-message flag (size below the spec size of the type), the Side
  // value. Stage B then only selects fields, so no path runs from the type
  // field through the size compare into every event register.
  typedef enum int {
    D_ADD, D_MODIFY, D_DELETE, D_ADD_ODD, D_DELETE_ODD, D_TRADE, D_TRADE_CXL,
    D_SEQ_RESET, D_DR, D_REFRESH_END, D_N
  } dtype_e;

  wire [15:0] typ = le16(i_buf, 2);
  logic [D_N-1:0] t_oh;
  logic [7:0]     t_lt, t_cls;
  logic [15:0]    t_side;
  always_comb begin
    t_oh = '0;
    t_oh[D_ADD]         = typ == T_ADD;
    t_oh[D_MODIFY]      = typ == T_MODIFY;
    t_oh[D_DELETE]      = typ == T_DELETE;
    t_oh[D_ADD_ODD]     = typ == T_ADD_ODD;
    t_oh[D_DELETE_ODD]  = typ == T_DELETE_ODD;
    t_oh[D_TRADE]       = typ == T_TRADE;
    t_oh[D_TRADE_CXL]   = typ == T_TRADE_CXL;
    t_oh[D_SEQ_RESET]   = typ == T_SEQ_RESET;
    t_oh[D_DR]          = typ == T_DR;
    t_oh[D_REFRESH_END] = typ == T_REFRESH_END;
    // Below 64 only the low 6 bits matter (one LUT each), no 16-bit compares.
    t_lt = {i_size < 16'd544, {7{i_size[15:6] == '0}} &
          {i_size[5:0] < 6'd32, i_size[5:0] < 6'd28, i_size[5:0] < 6'd20, i_size[5:0] < 6'd16,
           i_size[5:0] < 6'd12, i_size[5:0] < 6'd8, i_size[5:0] < 6'd4}};
    t_cls = '0;
    case (min_msg_size(typ))
      16'd8:   t_cls[1] = 1'b1;
      16'd12:  t_cls[2] = 1'b1;
      16'd16:  t_cls[3] = 1'b1;
      16'd20:  t_cls[4] = 1'b1;
      16'd28:  t_cls[5] = 1'b1;
      16'd32:  t_cls[6] = 1'b1;
      16'd544: t_cls[7] = 1'b1;
      default: t_cls[0] = 1'b1;
    endcase
    t_side = '0;
    for (int o = 16; o <= 26; o += 2)
      if (5'(o) == side_offset(typ)) t_side = le16(i_buf, o);
  end

  logic [1:0]        a_kind;
  logic [CH_W-1:0]   a_ch;
  logic              a_line;
  logic [63:0]       a_ts;
  logic [31:0]       a_seq;
  logic [31:0]       a_last;
  logic [1:0]        a_cause;
  logic [15:0]       a_size;
  logic [255:0]      a_buf;
  logic [D_N-1:0]    a_oh;
  logic [7:0]        a_lt;    // a_size below 4, 8, 12, 16, 20, 28, 32, 544
  logic [7:0]        a_cls;   // the type's spec size is that value (one-hot)
  // Short: below its type's spec size. The size compares and the type's class
  // are registered apart (both from the splitter's output registers, through
  // a 16-bit type decode and 16-bit compares: 3.05 ns as one cycle).
  wire               a_short = (a_lt & a_cls) != '0;
  logic [15:0]       a_side;
  logic              a_has_side;

  always_ff @(posedge clk) begin
    if (rst) a_kind <= 2'd0;
    else a_kind <= i_kind;
    a_ch <= i_ch;
    a_line <= i_line;
    a_ts <= i_ts;
    a_seq <= i_seq;
    a_last <= i_last;
    a_cause <= i_cause;
    a_size <= i_size;
    a_buf <= i_buf;
    a_oh <= t_oh;
    a_lt <= t_lt;
    a_cls <= t_cls;
    a_side <= t_side;
    a_has_side <= side_offset(typ) != 5'd0;
  end

  // ---------------------------------------------------------------- stage B
  wire [15:0] a_typ = le16(a_buf, 2);

  always_ff @(posedge clk) begin
    if (rst) begin
      ev_valid <= 1'b0;
      cnt_messages <= '0;
      cnt_short <= '0;
      cnt_bad_side <= '0;
      cnt_malformed_stream <= '0;
    end else begin
      ev_valid <= 1'b0;
      ev_op <= OP_NONE;
      ev_ch <= a_ch;
      ev_line <= 1'b0;
      ev_seq <= a_seq;
      ev_type <= '0;
      ev_size <= '0;
      ev_sec <= '0;
      ev_id <= '0;
      ev_price <= '0;
      ev_qty <= '0;
      ev_side <= '0;
      ev_aux <= '0;
      ev_aux64 <= '0;
      ev_ts <= '0;
      case (a_kind)
        K_MSG: begin
          cnt_messages <= cnt_messages + 32'd1;
          if (a_short) begin
            cnt_short <= cnt_short + 32'd1;
          end else begin
            if (a_has_side && a_side > 16'd1) cnt_bad_side <= cnt_bad_side + 32'd1;
            ev_valid <= 1'b1;
            ev_line <= a_line;
            ev_ts <= a_ts;
            ev_type <= a_typ;
            ev_size <= a_size;
            ev_op <= OP_OTHER;
            if (a_oh[D_ADD]) begin
              ev_op <= OP_ADD;
              ev_sec <= le32(a_buf, 4);
              ev_id <= le64(a_buf, 8);
              ev_price <= le32(a_buf, 16);
              ev_qty <= le32(a_buf, 20);
              ev_side <= le16(a_buf, 24);
              ev_aux <= {24'd0, a_buf[26*8 +: 8]};
              ev_aux64 <= {32'd0, le32(a_buf, 28)};
            end
            if (a_oh[D_MODIFY]) begin
              ev_op <= OP_MODIFY;
              ev_sec <= le32(a_buf, 4);
              ev_id <= le64(a_buf, 8);
              ev_qty <= le32(a_buf, 16);
              ev_side <= le16(a_buf, 20);
              ev_aux64 <= {32'd0, le32(a_buf, 24)};
            end
            if (a_oh[D_DELETE]) begin
              ev_op <= OP_DELETE;
              ev_sec <= le32(a_buf, 4);
              ev_id <= le64(a_buf, 8);
              ev_side <= le16(a_buf, 16);
            end
            if (a_oh[D_ADD_ODD]) begin
              ev_op <= OP_ADD_ODD;
              ev_sec <= le32(a_buf, 4);
              ev_id <= le64(a_buf, 8);
              ev_price <= le32(a_buf, 16);
              ev_qty <= le32(a_buf, 20);
              ev_aux <= {16'd0, le16(a_buf, 24)};
              ev_side <= le16(a_buf, 26);
            end
            if (a_oh[D_DELETE_ODD]) begin
              ev_op <= OP_DELETE_ODD;
              ev_sec <= le32(a_buf, 4);
              ev_id <= le64(a_buf, 8);
              ev_aux <= {16'd0, le16(a_buf, 16)};
              ev_side <= le16(a_buf, 18);
            end
            if (a_oh[D_TRADE]) begin
              ev_op <= OP_TRADE;
              ev_sec <= le32(a_buf, 4);
              ev_id <= {32'd0, le32(a_buf, 8)};
              ev_price <= le32(a_buf, 12);
              ev_qty <= le32(a_buf, 16);
              ev_aux <= {16'd0, le16(a_buf, 20)};
              ev_aux64 <= le64(a_buf, 24);
            end
            if (a_oh[D_TRADE_CXL]) begin
              ev_op <= OP_TRADE_CXL;
              ev_sec <= le32(a_buf, 4);
              ev_id <= {32'd0, le32(a_buf, 8)};
            end
            if (a_oh[D_SEQ_RESET]) begin
              ev_op <= OP_SEQ_RESET;
              ev_aux <= le32(a_buf, 4);
            end
            if (a_oh[D_DR]) begin
              ev_op <= OP_DR;
              ev_aux <= le32(a_buf, 4);
            end
            if (a_oh[D_REFRESH_END]) begin
              ev_op <= OP_REFRESH_END;
              ev_aux <= le32(a_buf, 4);
            end
          end
        end
        K_GAP: begin
          ev_valid <= 1'b1;
          ev_op <= OP_GAP;
          ev_sec <= a_last;
          ev_aux <= {30'd0, a_cause};
        end
        K_MALF: begin
          cnt_malformed_stream <= cnt_malformed_stream + 32'd1;
          ev_valid <= 1'b1;
          ev_op <= OP_MALFORMED;
          ev_line <= a_line;
          ev_ts <= a_ts;
          ev_sec <= a_last;
        end
        default: ;
      endcase
    end
  end

  // One message in stage A: the front end's idle check waits for it.
  assign busy = a_kind != 2'd0;

endmodule
