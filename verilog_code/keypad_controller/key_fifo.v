// -----------------------------------------------------------------------------
// key_fifo.v
// Synchronous First-Word Fall-Through (FWFT) power-of-two FIFO.
// Drops writes cleanly when full and ignores reads when empty.
// -----------------------------------------------------------------------------
module key_fifo #(
  parameter DATA_W = 4,
  parameter DEPTH  = 8   // Must be a power of 2 and >= 2
) (
  input  wire              clk,
  input  wire              rst_n,
  input  wire              wr_en,
  input  wire [DATA_W-1:0] wr_data,
  input  wire              rd_en,
  output wire [DATA_W-1:0] rd_data,
  output wire              full,
  output wire              empty,
  output wire [ADDR_W:0]   count
);

  function integer clog2;
    input integer value;
    integer v;
    begin
      v = value - 1;
      for (clog2 = 0; v > 0; clog2 = clog2 + 1)
        v = v >> 1;
    end
  endfunction

  localparam ADDR_W = clog2(DEPTH);

  localparam [ADDR_W:0] PTR_ZERO = 0;
  localparam [ADDR_W:0] PTR_ONE  = 1;

  reg [DATA_W-1:0] mem [0:DEPTH-1];
  reg [ADDR_W:0]   wr_ptr;
  reg [ADDR_W:0]   rd_ptr;

  wire do_wr;
  wire do_rd;

  assign empty   = (wr_ptr == rd_ptr);
  assign full    = (wr_ptr[ADDR_W] != rd_ptr[ADDR_W]) &&
                   (wr_ptr[ADDR_W-1:0] == rd_ptr[ADDR_W-1:0]);
  assign count   = wr_ptr - rd_ptr;
  assign rd_data = mem[rd_ptr[ADDR_W-1:0]];

  assign do_wr = wr_en && !full;
  assign do_rd = rd_en && !empty;

  integer i;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      wr_ptr <= PTR_ZERO;
      rd_ptr <= PTR_ZERO;
      for (i = 0; i < DEPTH; i = i + 1)
        mem[i] <= {DATA_W{1'b0}};
    end else begin
      if (do_wr) begin
        mem[wr_ptr[ADDR_W-1:0]] <= wr_data;
        wr_ptr <= wr_ptr + PTR_ONE;
      end
      if (do_rd) begin
        rd_ptr <= rd_ptr + PTR_ONE;
      end
    end
  end

`ifndef SYNTHESIS
  initial begin
    if ((DEPTH < 2) || ((DEPTH & (DEPTH - 1)) != 0)) begin
      $display("ERROR: key_fifo DEPTH (%0d) must be a power of 2 and >= 2.", DEPTH);
      $finish;
    end
  end
`endif

endmodule
