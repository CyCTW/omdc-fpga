// One order table (book_engine: tab0 / tab1): 2^AW buckets of DW bits, one
// read and one write port, read latency LAT cycles.
//
// Sized for UltraScale+ URAM: a bucket of four 139-bit entries (SLOT_W = 12)
// fits 576 bits = 8 URAMs side by side; 2^17 buckets = 32 URAMs cascaded, 256
// URAMs per table. A deep cascade needs pipeline registers, so the read data
// comes LAT cycles after the address. Writes go through the same input
// pipeline as reads (LAT - 1 stages), so accesses take effect in the order
// they are presented: a read presented after a write sees it, a read in the
// same cycle as a write to the same bucket sees the old content (LAT = 1 is a
// plain synchronous RAM).
//
// rd = mem[ra presented LAT cycles earlier], as of the writes presented
// before that read.

module order_table #(
  parameter int AW  = 17,
  parameter int DW  = 556,
  parameter int LAT = 1          // >= 1
) (
  input  logic          clk,
  input  logic          we,
  input  logic [AW-1:0] wa,
  input  logic [DW-1:0] wd,
  input  logic [AW-1:0] ra,
  output logic [DW-1:0] rd
);
  logic [DW-1:0] mem [1 << AW];

  logic          p_we [LAT];
  logic [AW-1:0] p_wa [LAT];
  logic [DW-1:0] p_wd [LAT];
  logic [AW-1:0] p_ra [LAT];

  always_comb begin
    p_we[0] = we;
    p_wa[0] = wa;
    p_wd[0] = wd;
    p_ra[0] = ra;
  end

  for (genvar i = 1; i < LAT; i++) begin : g_pipe
    always_ff @(posedge clk) begin
      p_we[i] <= p_we[i-1];
      p_wa[i] <= p_wa[i-1];
      p_wd[i] <= p_wd[i-1];
      p_ra[i] <= p_ra[i-1];
    end
  end

  always_ff @(posedge clk) begin
    if (p_we[LAT-1]) mem[p_wa[LAT-1]] <= p_wd[LAT-1];
    rd <= mem[p_ra[LAT-1]];
  end

endmodule
