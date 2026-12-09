// Test frame injector in front of the two MAC receive streams.
//
// The host writes one Ethernet frame (without preamble and FCS, byte 0 in bits
// 7:0 of word 0) into a 2 KiB buffer over the register file, sets its length
// and fires GO with a port; the injector plays the frame into that port's
// stream at one word per cycle, exactly as the MAC would. A port's stream comes
// from the injector instead of the MAC while its test mode bit is set (MAC
// beats are then dropped); the selection changes only when neither source is
// inside a frame, so no frame is ever cut. `sel` shows the selection in
// effect. A frame injected into a port that is not in test mode goes nowhere.
//
// GO is ignored while busy or with a length of 0 or more than 2048. The buffer
// may be rewritten once busy has fallen (it is read while busy).

module frame_inject #(
  parameter int AW = 9               // buffer words: 2^AW (2 KiB)
) (
  input  logic          clk,
  input  logic          rst,
  // control (register file)
  input  logic [1:0]    mode,        // [0] port A, [1] port B from the injector
  input  logic          buf_we,
  input  logic [AW-1:0] buf_addr,
  input  logic [31:0]   buf_data,
  input  logic          go,
  input  logic          go_port,     // 0 = A, 1 = B
  input  logic          go_err,      // MAC error flag on the last beat
  input  logic [AW+2:0] len,         // bytes
  output logic          busy,
  output logic [1:0]    sel,
  output logic [31:0]   count,       // frames injected
  // from the MACs
  input  logic          mac_a_valid,
  input  logic [31:0]   mac_a_data,
  input  logic [3:0]    mac_a_keep,
  input  logic          mac_a_last,
  input  logic          mac_a_err,
  input  logic          mac_b_valid,
  input  logic [31:0]   mac_b_data,
  input  logic [3:0]    mac_b_keep,
  input  logic          mac_b_last,
  input  logic          mac_b_err,
  // to the core
  output logic          a_valid,
  output logic [31:0]   a_data,
  output logic [3:0]    a_keep,
  output logic          a_last,
  output logic          a_err,
  output logic          b_valid,
  output logic [31:0]   b_data,
  output logic [3:0]    b_keep,
  output logic          b_last,
  output logic          b_err
);
  localparam int MAXB = 4 << AW;

  // ---------------------------------------------------------------- buffer
  logic [31:0] mem [2**AW];
  always_ff @(posedge clk)
    if (buf_we) mem[buf_addr] <= buf_data;

  // ---------------------------------------------------------------- player
  // Stage 0 issues the read address; stage 1 holds the RAM word with its
  // beat flags; stage 2 is the output register.
  logic [AW-1:0] ra;
  logic [AW:0]   left;               // words still to issue
  logic [1:0]    tail;               // len % 4
  logic          port, err;
  logic          p_v, p_last;
  logic [3:0]    p_keep;
  logic [31:0]   rd;
  logic          o_v, o_last, o_err, o_port;
  logic [3:0]    o_keep;
  logic [31:0]   o_data;

  wire go_ok = go && !busy && len != '0 && len <= (AW+3)'(MAXB);
  wire issue = left != '0;

  always_ff @(posedge clk) begin
    rd <= mem[ra];
    p_v <= issue;
    p_last <= left == (AW+1)'(1);
    p_keep <= left == (AW+1)'(1) && tail != 2'd0 ? 4'((1 << tail) - 1) : 4'hF;
    o_v <= p_v;
    o_data <= rd;
    o_keep <= p_keep;
    o_last <= p_last;
    o_err <= p_last && err;
    o_port <= port;
    if (issue) begin
      ra <= ra + 1'b1;
      left <= left - 1'b1;
    end
    if (o_v && o_last) begin
      busy <= 1'b0;
      count <= count + 1'b1;
    end
    if (go_ok) begin
      busy <= 1'b1;
      ra <= '0;
      left <= (AW+1)'((len + (AW+3)'(3)) >> 2);
      tail <= len[1:0];
      port <= go_port;
      err <= go_err;
    end
    if (rst) begin
      busy <= 1'b0;
      left <= '0;
      p_v <= 1'b0;
      o_v <= 1'b0;
      count <= '0;
    end
  end

  // ---------------------------------------------------------------- selection
  // A source is inside a frame from its first beat up to its last; the
  // injector's frame on a port spans from GO to its last beat.
  logic mac_in_a, mac_in_b;
  wire  inj_in_a = busy && !port;
  wire  inj_in_b = busy && port;
  always_ff @(posedge clk) begin
    if (mac_a_valid) mac_in_a <= !mac_a_last;
    if (mac_b_valid) mac_in_b <= !mac_b_last;
    if (!mac_in_a && !mac_a_valid && !inj_in_a) sel[0] <= mode[0];
    if (!mac_in_b && !mac_b_valid && !inj_in_b) sel[1] <= mode[1];
    if (rst) begin
      mac_in_a <= 1'b0;
      mac_in_b <= 1'b0;
      sel <= 2'b00;
    end
  end

  wire ia = o_v && !o_port;
  wire ib = o_v && o_port;
  assign a_valid = sel[0] ? ia : mac_a_valid;
  assign a_data  = sel[0] ? o_data : mac_a_data;
  assign a_keep  = sel[0] ? o_keep : mac_a_keep;
  assign a_last  = sel[0] ? o_last : mac_a_last;
  assign a_err   = sel[0] ? o_err : mac_a_err;
  assign b_valid = sel[1] ? ib : mac_b_valid;
  assign b_data  = sel[1] ? o_data : mac_b_data;
  assign b_keep  = sel[1] ? o_keep : mac_b_keep;
  assign b_last  = sel[1] ? o_last : mac_b_last;
  assign b_err   = sel[1] ? o_err : mac_b_err;

endmodule
