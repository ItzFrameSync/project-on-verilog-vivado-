// -----------------------------------------------------------------------------
// reset_sync.v
// Two-flip-flop asynchronous-assert, synchronous-deassert active-low reset bridge.
// -----------------------------------------------------------------------------
module reset_sync (
  input  wire clk,
  input  wire rst_n_async,
  output wire rst_n_sync
);

  (* ASYNC_REG = "TRUE" *) reg [1:0] sync_r;

  always @(posedge clk or negedge rst_n_async) begin
    if (!rst_n_async)
      sync_r <= 2'b00;
    else
      sync_r <= {sync_r[0], 1'b1};
  end

  assign rst_n_sync = sync_r[1];

endmodule
