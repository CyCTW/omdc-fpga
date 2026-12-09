// AXI4-Lite register file of the OMD-C core (plan section 4.10). The map is
// mirrored in include/obl/hwmodel/omdc_regs.hpp (the driver's view); the
// end-to-end testbench (tb_omdc_system) drives the core only through it.
//
// 32-bit registers, byte addresses (4 KiB), 32-bit accesses only (WSTRB is
// ignored).
// Reads take three cycles (address, a registered first-level select, data),
// writes two. Table entries are written through staging registers and a
// COMMIT register: writing COMMIT pulses the table's write enable for one
// cycle with the staged fields and the fields in the COMMIT word itself.
//
//   0x000 ID           RO  "OMDC" (0x4F4D4443)
//   0x004 VERSION      RO
//   0x008 PARAMS0      RO  [7:0] CH_W  [15:8] SLOT_W  [23:16] DMAX  [31:24] NREC
//   0x00C PARAMS1      RO  [7:0] NTAB  [15:8] EVQ_AW  [23:16] TB  [31:24] counters
//   0x010 SCRATCH      RW
//   0x014 CTRL         RW  [0] flush  [1] pause (book engine)  [2] late join
//                          [3] snapshot output enable
//   0x018 STATUS       RO  [0] idle  [1] engine idle  [2] snapshot output idle
//                          [3] AXI writer idle  [15:8] recovery pairs live
//   0x01C BOOK_CFG     RW  [3:0] depth  [12:8] order table bucket bits
//   0x020 HOLD_NS_LO / 0x024 HOLD_NS_HI       RW
//   0x028 DEDUP_NS_LO / 0x02C DEDUP_NS_HI     RW
//   0x030 TIME_LO      RO  reading it latches the upper half into TIME_HI
//   0x034 TIME_HI      RO
//   0x038 TIME_INC     RW  ns per clock cycle, 8.24 fixed point
//   0x03C TIME_LOAD_LO / 0x040 TIME_LOAD_HI   RW
//   0x044 TIME_CMD     WO  any write: the clock takes TIME_LOAD
//   0x100 TAB_IP       RW  channel table staging: destination IP
//   0x104 TAB_PORT     RW  [15:0] UDP port
//   0x108 TAB_COMMIT   WO  [7:0] entry  [15:8] channel  [16] line (B)  [31] valid
//   0x110 SEC_COMMIT   WO  security table: [16:0] SecurityCode  [28:17] slot  [31] valid
//   0x120 SLOT_CFG     RW  [16:0] SecurityCode  [22:20] spread table  [31:24] channel
//   0x124 SLOT_COMMIT  WO  [11:0] slot  [31] valid
//   0x130 BAND_LO, 0x134 BAND_UPPER, 0x138 BAND_STEP, 0x13C BAND_BASE,
//   0x140 BAND_RECIP_LO, 0x144 BAND_RECIP_HI ([0] = bit 32)       RW
//   0x148 BAND_COMMIT  WO  [3:0] band  [10:8] spread table  [31] valid
//   0x150 REC_COMMIT   WO  [7:0] pair  [15:8] refresh channel  [23:16] real-time channel  [31] valid
//   0x200 RING_BASE_LO / 0x204 RING_BASE_HI   RW  host ring (64-byte aligned)
//   0x208 RING_LOG2    RW  records in the ring: 2^RING_LOG2
//   0x20C RING_CONSUMED RW records the host has taken
//   0x210 REC_STARTED, 0x214 REC_WRITTEN, 0x218 SNAP_DROPPED, 0x21C SNAP_FIFO_HIGH,
//   0x220 AXI_LINES, 0x224 AXI_ERRORS        RO
//   0x228 LAD_BASE_LO / 0x22C LAD_BASE_HI     RW  price ladder memory (byte address; written
//                      while the book engine is paused, before its first event)
//   0x300 INJ_MODE     RW  frame injector (frame_inject.sv): [0] port A, [1] port B
//                          from the injector instead of the MAC
//   0x304 INJ_LEN      RW  [11:0] frame length in bytes (1..2048)
//   0x308 INJ_GO       WO  play the buffer: [0] port (B)  [1] MAC error flag on the last beat
//   0x30C INJ_STATUS   RO  [0] busy  [5:4] selection in effect (INJ_MODE once no frame is open)
//   0x310 INJ_COUNT    RO  frames injected
//   0x400 + 4 i        RO  counter i (0 <= i < NCNT; order in omdc_regs.hpp)
//   0x800 + 4 i        WO  injector buffer word i (frame bytes 4i..4i+3, byte 4i in [7:0])
//
// The book engine's tables must be written while it is paused (CTRL[1]) and
// STATUS[1] is set; the channel table and recovery pairs before traffic; the
// ring registers while the snapshot output is disabled.

module omdc_regs #(
  parameter int CH_W   = 4,
  parameter int SLOT_W = 5,
  parameter int DMAX   = 10,
  parameter int NREC   = 4,
  parameter int NTAB   = 8,
  parameter int EVQ_AW = 12,
  parameter int TB     = 15,
  parameter int NCNT   = 72      // counters (at most 128)
) (
  input  logic                    clk,
  input  logic                    rst,
  // AXI4-Lite slave
  input  logic                    s_awvalid,
  output logic                    s_awready,
  /* verilator lint_off UNUSEDSIGNAL */          // address bits 1:0
  input  logic [11:0]             s_awaddr,      // 4 KiB; bits 1:0 ignored
  input  logic                    s_wvalid,
  output logic                    s_wready,
  input  logic [31:0]             s_wdata,
  output logic                    s_bvalid,
  input  logic                    s_bready,
  output logic [1:0]              s_bresp,
  input  logic                    s_arvalid,
  output logic                    s_arready,
  input  logic [11:0]             s_araddr,
  /* verilator lint_on UNUSEDSIGNAL */
  output logic                    s_rvalid,
  input  logic                    s_rready,
  output logic [31:0]             s_rdata,
  output logic [1:0]              s_rresp,
  // control
  output logic                    flush,
  output logic                    cfg_pause,
  output logic                    cfg_late_join,
  output logic                    cfg_snap_enable,
  output logic [3:0]              cfg_depth,
  output logic [4:0]              cfg_bucket_bits,
  output logic [63:0]             cfg_hold_ns,
  output logic [63:0]             cfg_dedup_ns,
  output logic [31:0]             time_inc,
  output logic                    time_load,
  output logic [63:0]             time_load_val,
  input  logic [63:0]             now_ns,
  // channel table
  output logic                    tab_we,
  output logic [$clog2(NTAB)-1:0] tab_idx,
  output logic                    tab_valid,
  output logic [31:0]             tab_ip,
  output logic [15:0]             tab_port,
  output logic [CH_W-1:0]         tab_ch,
  output logic                    tab_line,
  // book engine tables
  output logic                    cfg_sec_we,
  output logic [16:0]             cfg_sec_addr,
  output logic                    cfg_sec_valid,
  output logic [SLOT_W-1:0]       cfg_sec_slot,
  output logic                    cfg_slot_we,
  output logic [SLOT_W-1:0]       cfg_slot_idx,
  output logic                    cfg_slot_valid,
  output logic [16:0]             cfg_slot_sec,
  output logic [2:0]              cfg_slot_tab,
  output logic [CH_W-1:0]         cfg_slot_ch,
  output logic                    cfg_band_we,
  output logic [2:0]              cfg_band_tab,
  output logic [3:0]              cfg_band_idx,
  output logic                    cfg_band_valid,
  output logic [31:0]             cfg_band_lo,
  output logic [31:0]             cfg_band_upper,
  output logic [31:0]             cfg_band_step,
  output logic [31:0]             cfg_band_base,
  output logic [32:0]             cfg_band_recip,
  // recovery pairs
  output logic                    cfg_rec_we,
  output logic [$clog2(NREC)-1:0] cfg_rec_idx,
  output logic                    cfg_rec_valid,
  output logic [CH_W-1:0]         cfg_rec_refresh,
  output logic [CH_W-1:0]         cfg_rec_rt,
  // snapshot output
  output logic [63:0]             cfg_ring_base,
  output logic [63:0]             cfg_lad_base,
  output logic [4:0]              cfg_ring_log2,
  output logic [31:0]             host_consumed,
  // frame injector
  output logic [1:0]              inj_mode,
  output logic [11:0]             inj_len,
  output logic                    inj_go,
  output logic                    inj_go_port,
  output logic                    inj_go_err,
  output logic                    inj_buf_we,
  output logic [8:0]              inj_buf_addr,
  output logic [31:0]             inj_buf_data,
  input  logic                    inj_busy,
  input  logic [1:0]              inj_sel,
  input  logic [31:0]             inj_count,
  // status
  input  logic                    st_idle,
  input  logic                    st_engine_idle,
  input  logic                    st_snap_idle,
  input  logic                    st_axi_idle,
  input  logic [NREC-1:0]         st_rec_live,
  input  logic [31:0]             st_rec_started,
  input  logic [31:0]             st_rec_written,
  input  logic [31:0]             st_snap_dropped,
  input  logic [31:0]             st_snap_fifo_high,
  input  logic [31:0]             st_axi_lines,
  input  logic [31:0]             st_axi_errors,
  input  logic [NCNT*32-1:0]      counters
);
  localparam logic [31:0] ID      = 32'h4F4D4443;
  localparam logic [31:0] VERSION = 32'h0001_0001;   // minor 1: frame injector

  // ---------------------------------------------------------------- writes
  logic [31:0] scratch, tab_ip_r, slot_cfg, band_lo, band_up, band_step, band_base, recip_lo, recip_hi;
  logic [15:0] tab_port_r;
  logic [31:0] hold_lo, hold_hi, dedup_lo, dedup_hi, tload_lo, tload_hi, base_lo, base_hi, lad_lo, lad_hi;
  logic [3:0]  ctrl;
  logic [12:0] book_cfg;

  assign s_awready = s_awvalid && s_wvalid && !s_bvalid;
  assign s_wready  = s_awready;
  assign s_bresp   = 2'b00;
  wire        wr = s_awready;
  wire [9:0]  wa = s_awaddr[11:2];
  wire [31:0] wd = s_wdata;

  assign flush           = ctrl[0];
  assign cfg_pause       = ctrl[1];
  assign cfg_late_join   = ctrl[2];
  assign cfg_snap_enable = ctrl[3];
  assign cfg_depth       = book_cfg[3:0];
  assign cfg_bucket_bits = book_cfg[12:8];
  assign cfg_hold_ns     = {hold_hi, hold_lo};
  assign cfg_dedup_ns    = {dedup_hi, dedup_lo};
  assign time_load_val   = {tload_hi, tload_lo};
  assign cfg_ring_base   = {base_hi, base_lo};
  assign cfg_lad_base    = {lad_hi, lad_lo};

  always_ff @(posedge clk) begin
    tab_we <= 1'b0;
    cfg_sec_we <= 1'b0;
    cfg_slot_we <= 1'b0;
    cfg_band_we <= 1'b0;
    cfg_rec_we <= 1'b0;
    time_load <= 1'b0;
    inj_go <= 1'b0;
    inj_buf_we <= wr && wa[9];
    inj_buf_addr <= wa[8:0];
    inj_buf_data <= wd;
    if (rst) begin
      s_bvalid <= 1'b0;
      scratch <= '0;
      ctrl <= 4'b0100;             // late join on
      book_cfg <= {5'd12, 4'd0, 4'd5};
      hold_lo <= 32'd50_000;
      hold_hi <= '0;
      dedup_lo <= 32'd1_000_000_000;
      dedup_hi <= '0;
      time_inc <= 32'h0310_0000;   // 3.0625 ns: about 326.5 MHz until software sets it
      base_lo <= '0;
      base_hi <= '0;
      lad_lo <= '0;
      lad_hi <= '0;
      cfg_ring_log2 <= 5'd10;
      host_consumed <= '0;
      inj_mode <= 2'b00;
      inj_len <= '0;
      inj_buf_we <= 1'b0;
    end else begin
      if (s_bvalid && s_bready) s_bvalid <= 1'b0;
      if (wr) begin
        s_bvalid <= 1'b1;
        case (wa)
          10'h004: scratch <= wd;
          10'h005: ctrl <= wd[3:0];
          10'h007: book_cfg <= {wd[12:8], 4'd0, wd[3:0]};
          10'h008: hold_lo <= wd;
          10'h009: hold_hi <= wd;
          10'h00A: dedup_lo <= wd;
          10'h00B: dedup_hi <= wd;
          10'h00E: time_inc <= wd;
          10'h00F: tload_lo <= wd;
          10'h010: tload_hi <= wd;
          10'h011: time_load <= 1'b1;
          10'h040: tab_ip_r <= wd;
          10'h041: tab_port_r <= wd[15:0];
          10'h042: begin
            tab_we <= 1'b1;
            tab_idx <= wd[$clog2(NTAB)-1:0];
            tab_ch <= wd[8 +: CH_W];
            tab_line <= wd[16];
            tab_valid <= wd[31];
            tab_ip <= tab_ip_r;
            tab_port <= tab_port_r;
          end
          10'h044: begin
            cfg_sec_we <= 1'b1;
            cfg_sec_addr <= wd[16:0];
            cfg_sec_slot <= wd[17 +: SLOT_W];
            cfg_sec_valid <= wd[31];
          end
          10'h048: slot_cfg <= wd;
          10'h049: begin
            cfg_slot_we <= 1'b1;
            cfg_slot_idx <= wd[SLOT_W-1:0];
            cfg_slot_valid <= wd[31];
            cfg_slot_sec <= slot_cfg[16:0];
            cfg_slot_tab <= slot_cfg[22:20];
            cfg_slot_ch <= slot_cfg[24 +: CH_W];
          end
          10'h04C: band_lo <= wd;
          10'h04D: band_up <= wd;
          10'h04E: band_step <= wd;
          10'h04F: band_base <= wd;
          10'h050: recip_lo <= wd;
          10'h051: recip_hi <= wd;
          10'h052: begin
            cfg_band_we <= 1'b1;
            cfg_band_idx <= wd[3:0];
            cfg_band_tab <= wd[10:8];
            cfg_band_valid <= wd[31];
            cfg_band_lo <= band_lo;
            cfg_band_upper <= band_up;
            cfg_band_step <= band_step;
            cfg_band_base <= band_base;
            cfg_band_recip <= {recip_hi[0], recip_lo};
          end
          10'h054: begin
            cfg_rec_we <= 1'b1;
            cfg_rec_idx <= wd[$clog2(NREC)-1:0];
            cfg_rec_refresh <= wd[8 +: CH_W];
            cfg_rec_rt <= wd[16 +: CH_W];
            cfg_rec_valid <= wd[31];
          end
          10'h080: base_lo <= wd;
          10'h081: base_hi <= wd;
          10'h082: cfg_ring_log2 <= wd[4:0];
          10'h083: host_consumed <= wd;
          10'h08A: lad_lo <= wd;
          10'h08B: lad_hi <= wd;
          10'h0C0: inj_mode <= wd[1:0];
          10'h0C1: inj_len <= wd[11:0];
          10'h0C2: begin
            inj_go <= 1'b1;
            inj_go_port <= wd[0];
            inj_go_err <= wd[1];
          end
          default: ;
        endcase
      end
    end
  end

  // ---------------------------------------------------------------- reads
  // Stage 0: AR accepted, address held. Stage 1: register value or one of
  // eight groups of eight counters, registered. Stage 2: RDATA.
  logic        r_s0, r_s1;
  logic [9:0]  r_a0;            // word address
  logic [9:3]  r_a1;
  logic [31:0] reg_v, grp_v [16];
  logic [31:0] status_q;
  logic [31:0] time_hi_sh;

  assign s_arready = !r_s0 && !r_s1 && !s_rvalid;
  assign s_rresp   = 2'b00;

  function automatic logic [31:0] cnt(input int i);
    return i < NCNT ? counters[32*i +: 32] : 32'd0;
  endfunction

  always_ff @(posedge clk) begin
    if (rst) begin
      r_s0 <= 1'b0;
      r_s1 <= 1'b0;
      s_rvalid <= 1'b0;
    end else begin
      r_s0 <= s_arvalid && s_arready;
      r_s1 <= r_s0;
      if (r_s1) s_rvalid <= 1'b1;
      else if (s_rready) s_rvalid <= 1'b0;
    end
    if (s_arvalid && s_arready) r_a0 <= s_araddr[11:2];
    // STATUS through a register of its own: the idle inputs are wide AND trees
    // across the core (event FIFO counts, every stage's state).
    status_q <= {16'd0, 8'(st_rec_live), 4'd0, st_axi_idle, st_snap_idle, st_engine_idle, st_idle};
    if (r_s0) begin
      r_a1 <= r_a0[9:3];
      for (int g = 0; g < 16; g++) grp_v[g] <= cnt(8 * g + 32'(r_a0[2:0]));
      case (r_a0)
        10'h000: reg_v <= ID;
        10'h001: reg_v <= VERSION;
        10'h002: reg_v <= {8'(NREC), 8'(DMAX), 8'(SLOT_W), 8'(CH_W)};
        10'h003: reg_v <= {8'(NCNT), 8'(TB), 8'(EVQ_AW), 8'(NTAB)};
        10'h004: reg_v <= scratch;
        10'h005: reg_v <= {28'd0, ctrl};
        10'h006: reg_v <= status_q;
        10'h007: reg_v <= {19'd0, book_cfg};
        10'h008: reg_v <= hold_lo;
        10'h009: reg_v <= hold_hi;
        10'h00A: reg_v <= dedup_lo;
        10'h00B: reg_v <= dedup_hi;
        10'h00C: begin
          reg_v <= now_ns[31:0];
          time_hi_sh <= now_ns[63:32];
        end
        10'h00D: reg_v <= time_hi_sh;
        10'h00E: reg_v <= time_inc;
        10'h00F: reg_v <= tload_lo;
        10'h010: reg_v <= tload_hi;
        10'h040: reg_v <= tab_ip_r;
        10'h041: reg_v <= {16'd0, tab_port_r};
        10'h048: reg_v <= slot_cfg;
        10'h04C: reg_v <= band_lo;
        10'h04D: reg_v <= band_up;
        10'h04E: reg_v <= band_step;
        10'h04F: reg_v <= band_base;
        10'h050: reg_v <= recip_lo;
        10'h051: reg_v <= recip_hi;
        10'h080: reg_v <= base_lo;
        10'h081: reg_v <= base_hi;
        10'h082: reg_v <= {27'd0, cfg_ring_log2};
        10'h083: reg_v <= host_consumed;
        10'h084: reg_v <= st_rec_started;
        10'h085: reg_v <= st_rec_written;
        10'h086: reg_v <= st_snap_dropped;
        10'h087: reg_v <= st_snap_fifo_high;
        10'h088: reg_v <= st_axi_lines;
        10'h089: reg_v <= st_axi_errors;
        10'h08A: reg_v <= lad_lo;
        10'h08B: reg_v <= lad_hi;
        10'h0C0: reg_v <= {30'd0, inj_mode};
        10'h0C1: reg_v <= {20'd0, inj_len};
        10'h0C3: reg_v <= {26'd0, inj_sel, 3'd0, inj_busy};
        10'h0C4: reg_v <= inj_count;
        default: reg_v <= '0;
      endcase
    end
    if (r_s1) s_rdata <= r_a1[9:8] == 2'b01 ? (r_a1[7] == 1'b0 ? grp_v[r_a1[6:3]] : 32'd0) : reg_v;
  end

endmodule
