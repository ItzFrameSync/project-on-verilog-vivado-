// -----------------------------------------------------------------------------
// keypad_top.v
// Board-level top wrapper integrating:
//   reset_sync -> tick_gen (scan/deb/refresh) -> keypad_controller ->
//   key_decoder -> key_fifo -> 4-digit history buffer -> seg7_driver
//
// Default timing parameters target a 50 MHz system clock:
//   SCAN_DIV     = 500    (10 us per scan tick; SETTLE_TICKS=3 => 30 us/col)
//   DEB_DIV      = 50_000 (1 ms per debounce tick; DEBOUNCE_TICKS=10 => 10 ms)
//   REFRESH_DIV  = 50_000 (1 ms per digit => 250 Hz 4-digit refresh)
// -----------------------------------------------------------------------------
module keypad_top #(
  parameter SCAN_DIV        = 500,
  parameter DEB_DIV         = 50000,
  parameter REFRESH_DIV     = 50000,
  parameter SETTLE_TICKS    = 3,
  parameter DEBOUNCE_TICKS  = 10,
  parameter FIFO_DEPTH      = 8,
  parameter ACTIVE_LOW_ROWS = 1'b0,
  parameter ACTIVE_LOW_COLS = 1'b0,
  parameter OPEN_DRAIN_COLS = 1'b0, // Set 1 with ACTIVE_LOW_COLS=1 if matrix has no diodes
  parameter ACTIVE_LOW_SEG  = 1'b1,
  parameter ACTIVE_LOW_AN   = 1'b1
) (
  input  wire       clk,
  input  wire       rst_n,         // Active-low external reset pin
  input  wire       scan_en,       // Active-high keypad scan/drive enable
  input  wire [3:0] kp_row,        // Keypad matrix row pins
  output wire [3:0] kp_col,        // Keypad matrix column pins
  output wire       key_valid,     // 1-clk strobe on each accepted key press
  output wire [3:0] key_code,      // Decoded hex legend (0-9, A-D, E=*, F=#)
  output wire [7:0] key_ascii,     // Decoded ASCII character
  output wire [2:0] state_debug,   // 3-bit debug view of one-hot FSM state
  input  wire       fifo_rd_en,    // Consumer FIFO read enable
  output wire [3:0] fifo_rd_data,  // Head of key FIFO (decoded hex code)
  output wire       fifo_empty,
  output wire       fifo_full,
  output wire [6:0] seg,           // 7-segment display segments
  output wire [3:0] an             // 7-segment display digit enables
);

  wire       rst_n_s;
  wire       scan_tick;
  wire       deb_tick;
  wire       refresh_tick;
  wire [3:0] col_drv;
  wire [3:0] raw_key_code;
  wire [3:0] dec_hex;
  wire [7:0] dec_ascii;

  reg [15:0] disp_digits;
  reg [3:0]  disp_valid;

  // ---------------------------------------------------------------------------
  // Reset synchronizer
  // ---------------------------------------------------------------------------
  reset_sync u_rst_sync (
    .clk         (clk),
    .rst_n_async (rst_n),
    .rst_n_sync  (rst_n_s)
  );

  // ---------------------------------------------------------------------------
  // Synchronous clock-enable tick generators (single global clock domain)
  // ---------------------------------------------------------------------------
  tick_gen #(.DIVISOR(SCAN_DIV)) u_scan_tick (
    .clk   (clk),
    .rst_n (rst_n_s),
    .en    (scan_en),
    .tick  (scan_tick)
  );

  tick_gen #(.DIVISOR(DEB_DIV)) u_deb_tick (
    .clk   (clk),
    .rst_n (rst_n_s),
    .en    (scan_en),
    .tick  (deb_tick)
  );

  tick_gen #(.DIVISOR(REFRESH_DIV)) u_refresh_tick (
    .clk   (clk),
    .rst_n (rst_n_s),
    .en    (1'b1),
    .tick  (refresh_tick)
  );

  // ---------------------------------------------------------------------------
  // Core one-hot Moore keypad controller
  // ---------------------------------------------------------------------------
  keypad_controller #(
    .SETTLE_TICKS    (SETTLE_TICKS),
    .DEBOUNCE_TICKS  (DEBOUNCE_TICKS),
    .ACTIVE_LOW_ROWS (ACTIVE_LOW_ROWS),
    .ACTIVE_LOW_COLS (ACTIVE_LOW_COLS)
  ) u_keypad (
    .clk         (clk),
    .rst_n       (rst_n_s),
    .scan_tick   (scan_tick),
    .deb_tick    (deb_tick),
    .row         (kp_row),
    .col_drive   (scan_en),
    .col_select  (col_drv),
    .key_code    (raw_key_code),
    .key_valid   (key_valid),
    .state_debug (state_debug)
  );

  // Optional open-drain column drivers to prevent shorts without matrix diodes
  genvar gi;
  generate
    for (gi = 0; gi < 4; gi = gi + 1) begin : g_col_drv
      if (OPEN_DRAIN_COLS) begin : g_od
        assign kp_col[gi] = ACTIVE_LOW_COLS ?
                            (col_drv[gi] ? 1'bz : 1'b0) :
                            (col_drv[gi] ? 1'b1 : 1'bz);
      end else begin : g_pp
        assign kp_col[gi] = col_drv[gi];
      end
    end
  endgenerate

  // ---------------------------------------------------------------------------
  // Physical key legend decoder
  // ---------------------------------------------------------------------------
  key_decoder u_decoder (
    .raw_code   (raw_key_code),
    .hex_code   (dec_hex),
    .ascii_code (dec_ascii)
  );

  assign key_code  = dec_hex;
  assign key_ascii = dec_ascii;

  // ---------------------------------------------------------------------------
  // Synchronous key-event FIFO
  // ---------------------------------------------------------------------------
  key_fifo #(
    .DATA_W (4),
    .DEPTH  (FIFO_DEPTH)
  ) u_fifo (
    .clk     (clk),
    .rst_n   (rst_n_s),
    .wr_en   (key_valid),
    .wr_data (dec_hex),
    .rd_en   (fifo_rd_en),
    .rd_data (fifo_rd_data),
    .full    (fifo_full),
    .empty   (fifo_empty),
    .count   ()
  );

  // ---------------------------------------------------------------------------
  // 4-digit shift register holding the last 4 pressed keys for 7-seg display
  // ---------------------------------------------------------------------------
  always @(posedge clk or negedge rst_n_s) begin
    if (!rst_n_s) begin
      disp_digits <= 16'h0000;
      disp_valid  <= 4'b0000;
    end else if (key_valid) begin
      disp_digits <= {disp_digits[11:0], dec_hex};
      disp_valid  <= {disp_valid[2:0],   1'b1};
    end
  end

  // ---------------------------------------------------------------------------
  // Multiplexed 4-digit 7-segment display driver
  // ---------------------------------------------------------------------------
  seg7_driver #(
    .ACTIVE_LOW_SEG (ACTIVE_LOW_SEG),
    .ACTIVE_LOW_AN  (ACTIVE_LOW_AN)
  ) u_seg7 (
    .clk          (clk),
    .rst_n        (rst_n_s),
    .refresh_tick (refresh_tick),
    .digits       (disp_digits),
    .valid_mask   (disp_valid),
    .seg          (seg),
    .an           (an)
  );

endmodule
