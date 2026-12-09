// 10GBASE-R receive MAC: 32-bit XGMII-style PCS output → the core's MAC
// stream (a_* / b_* of omdc_card_core), with the FCS checked.
//
// Why: the 10G/25G Ethernet Subsystem's MAC is a separately licensed feature;
// its BASE-R PCS/PMA alone is included with Vivado. The shell can configure
// the subsystem as PCS/PMA only (32-bit) and put this module between it and
// the core. Receive only (the card never transmits).
//
// Input, one word per cycle where en = 1 (the PCS's 64b/66b gearbox leaves
// gaps): d[8k+7:8k] is lane k, lane 0 first on the wire, c[k] = 1 marks a
// control character. A frame is /S/ (FB, control) in lane 0, then 55 55 55 in
// lanes 1–3, the word 55 55 55 D5 (SFD), the frame bytes (destination MAC
// first, FCS last), and /T/ (FD, control) in the lane after the last byte. On
// the 32-bit interface /S/ is always in lane 0 (64b/66b start blocks begin in
// lane 0 or lane 4 of a 64-bit block).
//
// Output (cut-through, registered, no backpressure): every word of frame bytes
// leaves one cycle after it arrives (keep 1111, not last). The word with /T/
// in lane k > 0 leaves as a beat with its k bytes (keep 0…01…1, not last), and
// every frame ends with a terminator beat in the cycle after /T/: data 0,
// keep 0, last 1, err = FCS wrong. The core accepts this form (the frontend
// takes the frame length from the UDP header and skips the bytes after it;
// rx_cdc's own terminator is the same beat); waiting for /T/ before sending a
// word would delay every word by one cycle to save one beat per frame.
// The FCS is passed on (the frontend skips it like padding).
//
// Errors: any control character inside a frame other than /T/ (/E/, a new /S/,
// a link fault ordered set) ends the frame there: the bytes of that word are
// discarded and the terminator carries err = 1; a new /S/ in lane 0 also starts
// the next frame. A frame whose /S/ lanes or SFD word are not as above is
// discarded before any of its bytes leave (no beats at all), as is an error in
// the first word of frame bytes (nothing left yet, so nothing to terminate).
// So the core sees either nothing of a frame or all its beats up to a last
// beat. err_cnt counts the frames ended with err = 1 (FCS or control error),
// drop_cnt the frames discarded before their first beat.

module xgmii_rx (
  input  logic        clk,
  input  logic        rst,          // synchronous to clk
  input  logic        en,
  input  logic [31:0] d,
  input  logic [3:0]  c,
  output logic        m_valid,
  output logic [31:0] m_data,
  output logic [3:0]  m_keep,
  output logic        m_last,
  output logic        m_err,
  output logic [31:0] err_cnt,
  output logic [31:0] drop_cnt
);
  localparam logic [7:0]  XS = 8'hFB, XT = 8'hFD, PRE = 8'h55;
  localparam logic [31:0] SFD_W = 32'hD555_5555;
  localparam logic [31:0] RESIDUE = 32'hDEBB_20E3;   // CRC register after data + FCS

  function automatic logic [31:0] crc_byte(input logic [31:0] r, input logic [7:0] b);
    logic [31:0] x;
    x = r;
    for (int i = 0; i < 8; i++) x = (x >> 1) ^ (32'hEDB8_8320 & {32{x[0] ^ b[i]}});
    return x;
  endfunction
  // The CRC is linear over GF(2): output bit i after n bytes is the XOR of the
  // inputs {d[8n-1:0], crc} selected by row i of a constant matrix, built here
  // from the bit-serial definition. Written as masked reductions so synthesis
  // sees flat XOR trees (≤ 64 inputs: 3 LUT levels, most rows 2).
  function automatic logic [63:0] crc_row(input int n, input logic [4:0] i);
    logic [63:0] row;
    logic [31:0] r, dd;
    row = '0;
    for (int j = 0; j < 64; j++) begin
      r  = j < 32 ? 32'd1 << j : 32'd0;
      dd = j < 32 ? 32'd0 : 32'd1 << (j - 32);
      for (int q = 0; q < 4; q++) if (q < n) r = crc_byte(r, dd[8*q +: 8]);
      // data bits beyond byte n-1 are not inputs (the bytes are not consumed)
      row[j] = (j < 32 + 8 * n) ? r[i] : 1'b0;
    end
    return row;
  endfunction

  // CRC after bytes 0..n-1 of d, for n = 1..4. Timing: crc runs over the full
  // words only (its D input is the bare XOR tree of crc_n[4]; reset and hold
  // go to the flip-flop's set and enable); the /T/ word's partial CRC goes to
  // its own register crc_t, chosen by the control bits alone, and the FCS is
  // compared in the cycle after /T/ (the terminator's cycle).
  logic [31:0] crc_n [1:4];
  logic [31:0] crc;
  logic [31:0] crc_t;   // CRC after the bytes before /T/ (lane 1–3)
  logic        t0;      // /T/ was in lane 0: the FCS ended with the last full word
  for (genvar n = 1; n <= 4; n++) begin : g_n
    for (genvar i = 0; i < 32; i++) begin : g_i
      localparam logic [63:0] ROW = crc_row(n, 5'(i));
      assign crc_n[n][i] = ^(ROW & {d, crc});
    end
  end

  typedef enum logic [1:0] {S_IDLE, S_SFD, S_DATA} st_t;
  st_t st;
  logic open;      // a beat of this frame has left: it must be terminated
  logic fin;       // terminator due this cycle (frame ended last cycle)
  logic fin_bad;   // ... ended by a control error

  // first control lane of the word (4 = none)
  logic [2:0] k;
  always_comb begin
    k = 3'd4;
    for (int i = 3; i >= 0; i--) if (c[i]) k = 3'(i);
  end
  wire       start_w = c == 4'b0001 && d == {PRE, PRE, PRE, XS};
  wire       is_t    = k != 3'd4 && d[8*k[1:0] +: 8] == XT;

  // the frame's FCS check, in the terminator's cycle. crc cannot change in that
  // cycle (no full word can follow /T/ directly; an SFD word only after a new
  // /S/ cut the frame, and then fin_bad is set anyway)
  wire fcs_bad = fin_bad || (t0 ? crc : crc_t) != RESIDUE;

  always_ff @(posedge clk) begin
    if (en && st == S_SFD) crc <= '1;
    else if (en && st == S_DATA && k == 3'd4) crc <= crc_n[4];
    // (when the word ends the frame with a control error, crc_t is unused)
    if (en && st == S_DATA && k != 3'd4) begin
      crc_t <= c[1] ? crc_n[1] : c[2] ? crc_n[2] : crc_n[3];
      t0    <= c[0];
    end
  end

  always_ff @(posedge clk) begin
    m_valid <= 1'b0;
    m_last  <= 1'b0;
    m_err   <= 1'b0;
    m_data  <= d;
    m_keep  <= 4'hF;
    if (fin) begin
      // terminator for the frame that ended last cycle
      m_valid <= 1'b1;
      m_data  <= 32'd0;
      m_keep  <= 4'd0;
      m_last  <= 1'b1;
      m_err   <= fcs_bad;
      if (fcs_bad) err_cnt <= err_cnt + 1;
    end
    fin <= 1'b0;
    if (en) begin
      unique case (st)
        S_IDLE: if (start_w) st <= S_SFD;
        S_SFD: begin
          // a bad SFD word: nothing of the frame has left, drop it
          st <= c == 4'd0 && d == SFD_W ? S_DATA : S_IDLE;
          if (!(c == 4'd0 && d == SFD_W)) drop_cnt <= drop_cnt + 1;
          open <= 1'b0;
        end
        S_DATA: begin
          if (k == 3'd4) begin
            m_valid <= 1'b1;               // a full word of frame bytes
            open    <= 1'b1;
          end else begin
            st <= start_w ? S_SFD : S_IDLE;
            if (is_t && k != 3'd0) begin
              m_valid <= 1'b1;             // the last k bytes
              m_keep  <= 4'((1 << k) - 1);
            end
            // terminator next cycle; an empty frame (/T/ right after the SFD)
            // has nothing to terminate unless this word left bytes
            fin     <= open || (is_t && k != 3'd0);
            // (a control error discards the word's bytes; in the first word
            // nothing has left, so there is nothing to terminate)
            fin_bad <= !is_t;
            if (!is_t && !open) drop_cnt <= drop_cnt + 1;
          end
        end
        default: st <= S_IDLE;
      endcase
    end
    if (rst) begin
      st       <= S_IDLE;
      fin      <= 1'b0;
      m_valid  <= 1'b0;
      open     <= 1'b0;
      err_cnt  <= '0;
      drop_cnt <= '0;
    end
  end

`ifdef VERILATOR
  // the terminator's cycle never carries a beat of its own: the cycle after
  // /T/ cannot be a frame-byte word (an /S/ word and the SFD come first)
  always_ff @(posedge clk) if (!rst && fin && en && st == S_DATA)
    $error("xgmii_rx: frame bytes in the terminator cycle");
`endif
endmodule
