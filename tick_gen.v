// -----------------------------------------------------------------------------
// tick_gen.v
// Synchronous single-cycle clock-enable generator (avoids derived clocks).
// Emits a 1-clock pulse on `tick` every DIVISOR enabled clock cycles.
// -----------------------------------------------------------------------------
module tick_gen #(
  parameter DIVISOR = 500
) (
  input  wire clk,
  input  wire rst_n,
  input  wire en,
  output reg  tick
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

  localparam CNT_W = (DIVISOR > 1) ? clog2(DIVISOR) : 1;

  localparam [CNT_W-1:0] CNT_ZERO = 0;
  localparam [CNT_W-1:0] CNT_ONE  = 1;
  localparam [CNT_W-1:0] CNT_MAX  = DIVISOR - 1;

  reg [CNT_W-1:0] cnt;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cnt  <= CNT_ZERO;
      tick <= 1'b0;
    end else if (!en) begin
      cnt  <= CNT_ZERO;
      tick <= 1'b0;
    end else if (cnt == CNT_MAX) begin
      cnt  <= CNT_ZERO;
      tick <= 1'b1;
    end else begin
      cnt  <= cnt + CNT_ONE;
      tick <= 1'b0;
    end
  end

`ifndef SYNTHESIS
  initial begin
    if (DIVISOR < 1) begin
      $display("ERROR: tick_gen DIVISOR (%0d) must be >= 1.", DIVISOR);
      $finish;
    end
  end
`endif

endmodule
