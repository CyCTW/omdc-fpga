// 64-byte line writes (snap_dma wl_*) -> AXI4 write bursts, for the PCIe
// bridge's AXI slave port (host memory) or any AXI memory.
//
// Each line becomes one INCR burst of 64 / (DW / 8) beats of DW bits (one
// beat at 512 bits, four at 128), all with one ID, so the bursts complete in
// order and PCIe posted writes keep that order: a record's last line reaches
// host memory after the lines before it.
//
// A 4-entry line FIFO decouples wl_ready from the AXI ready signals (wl_ready
// depends only on registers). AW goes out as soon as a line is queued and at
// most MAX_OUT bursts wait for their write response; the W beats of a line
// start only after its AW handshake, so no interconnect has to hold data for
// an address it has not seen. Error responses are counted, not retried.

module axi_line_writer #(
  parameter int DW      = 512,   // AXI data width: 128, 256 or 512
  parameter int MAX_OUT = 16     // bursts in flight (write responses outstanding)
) (
  input  logic              clk,
  input  logic              rst,
  input  logic              wl_valid,
  output logic              wl_ready,
  input  logic [63:0]       wl_addr,
  input  logic [511:0]      wl_data,
  // AXI4 write channels (ID 0, the shell ties the rest)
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
  // status
  output logic [31:0]       cnt_lines,       // write responses received
  output logic [31:0]       cnt_errors,      // of those, not OKAY
  output logic              idle
);
  localparam int BEATS = 512 / DW;
  localparam int BW    = BEATS > 1 ? $clog2(BEATS) : 1;
  localparam int OW    = $clog2(MAX_OUT + 1);

  logic [63:0]  m_addr [4];
  logic [511:0] m_data [4];
  logic [2:0]   wp, awp, awd, wdp;   // queued, AW loaded, AW accepted, W done
  logic [BW-1:0] beat;
  logic [OW-1:0] out_n;

  wire [2:0] used    = wp - wdp;  // W never runs ahead of AW: wdp is the oldest pointer
  assign wl_ready    = used != 3'd4;
  wire push          = wl_valid && wl_ready;
  wire aw_free       = !m_awvalid || m_awready;
  wire aw_load       = aw_free && awp != wp && out_n != OW'(MAX_OUT);
  wire w_free        = !m_wvalid || m_wready;
  wire w_load        = w_free && wdp != awd;
  wire b_done        = m_bvalid && m_bready;

  assign m_awlen   = 8'(BEATS - 1);
  assign m_awsize  = 3'($clog2(DW / 8));
  assign m_awburst = 2'b01;
  assign m_wstrb   = '1;
  assign m_bready  = 1'b1;

  always_ff @(posedge clk) begin
    if (push) begin
      m_addr[wp[1:0]] <= wl_addr;
      m_data[wp[1:0]] <= wl_data;
    end
    if (rst) begin
      wp <= '0;
      awp <= '0;
      awd <= '0;
      wdp <= '0;
      beat <= '0;
      out_n <= '0;
      m_awvalid <= 1'b0;
      m_wvalid <= 1'b0;
      m_wlast <= 1'b0;
      cnt_lines <= '0;
      cnt_errors <= '0;
    end else begin
      if (push) wp <= wp + 3'd1;
      if (aw_load) begin
        m_awvalid <= 1'b1;
        m_awaddr <= m_addr[awp[1:0]];
        awp <= awp + 3'd1;
      end else if (m_awready) begin
        m_awvalid <= 1'b0;
      end
      if (w_load) begin
        m_wvalid <= 1'b1;
        m_wdata <= m_data[wdp[1:0]][DW*beat +: DW];
        m_wlast <= 32'(beat) == BEATS - 1;
        if (32'(beat) == BEATS - 1) begin
          beat <= '0;
          wdp <= wdp + 3'd1;
        end else begin
          beat <= beat + 1'b1;
        end
      end else if (m_wready) begin
        m_wvalid <= 1'b0;
      end
      if (m_awvalid && m_awready) awd <= awd + 3'd1;
      out_n <= out_n + OW'(aw_load) - OW'(b_done);
      if (b_done) begin
        cnt_lines <= cnt_lines + 32'd1;
        if (m_bresp != 2'b00) cnt_errors <= cnt_errors + 32'd1;
      end
    end
  end

  assign idle = wp == wdp && !m_awvalid && !m_wvalid && out_n == '0;

endmodule
