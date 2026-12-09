// Formal harness for pkt_fifo (hw/formal/pkt_fifo.ys): the parser side sends
// well-formed frames (with in_sop: in_words words, the last one flagged last;
// words may come with gaps; frames larger than the FIFO are refused), the
// arbiter side pops, drops and takes metas as its contract allows (assumed in
// pkt_fifo.sv under FORMAL). Meta is not checked here (1 bit, held at 0).
module pkt_fifo_formal (
  input logic        clk,
  input logic        in_valid,
  input logic        in_sop,
  input logic [13:0] in_words,
  input logic [33:0] in_word,
  input logic        meta_pop,
  input logic [2:0]  pop_n,
  input logic        drop
);
  logic        meta_empty, frame_end;
  logic [0:0]  meta_head;
  logic [3:0]  avail;
  logic [135:0] heads;
  logic [31:0] dropped_frames;
  pkt_fifo #(.DEPTH(8), .MW(1)) dut (
    .clk, .rst(1'b0), .in_valid, .in_sop, .in_words, .in_meta(1'b0), .in_word,
    .meta_empty, .meta_head, .meta_pop, .avail, .heads, .pop_n, .frame_end, .drop, .dropped_frames
  );

  logic [4:0] rem = '0;   // words still to come in the current frame
  always_ff @(posedge clk)
    if (in_valid) rem <= in_sop ? 5'(in_words) - 5'd1 : rem - 5'd1;
  always_comb begin
    // Data bits 31..2 held at 0: the FIFO moves every data bit the same way,
    // so two data bits (with err and last) tell words apart; keeps the
    // problem small enough for the built-in solver.
    assume (in_word[31:2] == '0);
    if (in_valid) begin
      assume (in_sop == (rem == 5'd0));
      if (in_sop) assume (in_words >= 14'd1 && in_words <= 14'd20 && in_word[32] == (in_words == 14'd1));
      else assume (in_word[32] == (rem == 5'd1));
    end
  end
endmodule
