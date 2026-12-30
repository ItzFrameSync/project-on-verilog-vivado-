// -----------------------------------------------------------------------------
// keypad_controller.v
// Strict Verilog-2001 one-hot Moore FSM 4x4 matrix keypad controller.
//
// Features:
// - 8-state one-hot FSM (bits [4:1] align directly to COL3..COL0)
// - Parallel nibble-based one-hot fault detector (recovers from all 248 illegal
//   0-hot and multi-hot states with no carry chain)
// - Pure Moore registered outputs (glitch-free col_select, key_code, key_valid)
// - 2-FF asynchronous row synchronizer + parameterized settle dwell ticks
// - Synchronous clock-enable ticks (scan_tick, deb_tick) — single clock domain
// - Shared press & release debounce counter; continuous glitch/bounce abort
// - Single-key (one-hot row) validation to reject simultaneous same-column presses
// - Round-robin resume after release or abort to prevent column starvation
// - Pure OR-gate one-hot-to-binary encoder
// -----------------------------------------------------------------------------
module keypad_controller #(
  parameter SETTLE_TICKS    = 3,     // >= 3 guarantees 2-FF sync flush even if scan_tick=1
  parameter DEBOUNCE_TICKS  = 10,    // e.g. 10 ticks at 1 ms deb_tick = 10 ms debounce
  parameter ACTIVE_LOW_ROWS = 1'b0,  // 1 for pull-up active-low rows
  parameter ACTIVE_LOW_COLS = 1'b0   // 1 for active-low column drive
) (
  input  wire       clk,
  input  wire       rst_n,           // Active-low reset (drive via reset_sync)
  input  wire       scan_tick,       // Clock-enable pulse for column settle timing
  input  wire       deb_tick,        // Clock-enable pulse for press/release debounce
  input  wire [3:0] row,             // Raw asynchronous keypad row inputs
  input  wire       col_drive,       // 1 = scan/drive enabled, 0 = park in ST_IDLE
  output wire [3:0] col_select,      // Active column drive (polarity parameterized)
  output wire [3:0] key_code,        // Raw matrix code {col_idx[1:0], row_idx[1:0]}
  output wire       key_valid,       // 1-clk Moore pulse in ST_KEY_DETECTED
  output reg  [2:0] state_debug      // 3-bit debug view of one-hot FSM state
);

  // ---------------------------------------------------------------------------
  // Verilog-2001 constant & pure hardware helper functions
  // ---------------------------------------------------------------------------
  function integer clog2;
    input integer value;
    integer v;
    begin
      v = value - 1;
      for (clog2 = 0; v > 0; clog2 = clog2 + 1)
        v = v >> 1;
    end
  endfunction

  function is_onehot4;
    input [3:0] v;
    begin
      is_onehot4 = (v == 4'b0001) || (v == 4'b0010) ||
                   (v == 4'b0100) || (v == 4'b1000);
    end
  endfunction

  // Exact 4-bit one-hot to 2-bit binary encoder using only two OR gates
  function [1:0] onehot4_to_bin;
    input [3:0] v;
    begin
      onehot4_to_bin = {v[3] | v[2], v[3] | v[1]};
    end
  endfunction

  // ---------------------------------------------------------------------------
  // Sized localparams (zero width-mismatch warnings)
  // ---------------------------------------------------------------------------
  localparam DEB_CNT_W = (DEBOUNCE_TICKS > 1) ? clog2(DEBOUNCE_TICKS) : 1;
  localparam SET_CNT_W = (SETTLE_TICKS   > 1) ? clog2(SETTLE_TICKS)   : 1;

  localparam [DEB_CNT_W-1:0] DEB_ZERO = 0;
  localparam [DEB_CNT_W-1:0] DEB_ONE  = 1;
  localparam [DEB_CNT_W-1:0] DEB_MAX  = DEBOUNCE_TICKS - 1;

  localparam [SET_CNT_W-1:0] SET_ZERO = 0;
  localparam [SET_CNT_W-1:0] SET_ONE  = 1;
  localparam [SET_CNT_W-1:0] SET_MAX  = SETTLE_TICKS - 1;

  localparam [3:0] ROW_IDLE = ACTIVE_LOW_ROWS ? 4'b1111 : 4'b0000;

  // ---------------------------------------------------------------------------
  // One-hot FSM state encoding (8 flip-flops, 1 bit hot per state)
  // Bits [4:1] align directly with one-hot columns [COL3:COL0].
  // ---------------------------------------------------------------------------
  localparam ST_IDLE_IDX     = 0;
  localparam ST_COL0_IDX     = 1;
  localparam ST_COL1_IDX     = 2;
  localparam ST_COL2_IDX     = 3;
  localparam ST_COL3_IDX     = 4;
  localparam ST_DEBOUNCE_IDX = 5;
  localparam ST_DETECTED_IDX = 6;
  localparam ST_RELEASE_IDX  = 7;

  localparam [7:0] ST_IDLE         = 8'd1 << ST_IDLE_IDX;
  localparam [7:0] ST_COL0         = 8'd1 << ST_COL0_IDX;
  localparam [7:0] ST_COL1         = 8'd1 << ST_COL1_IDX;
  localparam [7:0] ST_COL2         = 8'd1 << ST_COL2_IDX;
  localparam [7:0] ST_COL3         = 8'd1 << ST_COL3_IDX;
  localparam [7:0] ST_DEBOUNCE     = 8'd1 << ST_DEBOUNCE_IDX;
  localparam [7:0] ST_KEY_DETECTED = 8'd1 << ST_DETECTED_IDX;
  localparam [7:0] ST_RELEASE_WAIT = 8'd1 << ST_RELEASE_IDX;

  // ---------------------------------------------------------------------------
  // Internal registers and wires
  // ---------------------------------------------------------------------------
  (* fsm_encoding = "user" *) reg [7:0] state;
  reg [7:0] next_state;
  reg [7:0] next_col_state;

  (* ASYNC_REG = "TRUE" *) reg [3:0] row_meta, row_sync;
  wire [3:0] row_norm;

  reg [3:0]           col_select_r;   // Active-high internal column driver
  reg [3:0]           latched_row;    // One-hot row captured on debounce entry
  reg [3:0]           key_code_r;     // Registered Moore key code output
  reg [DEB_CNT_W-1:0] debounce_cnt;
  reg [SET_CNT_W-1:0] settle_cnt;

  wire debounce_done;
  wire settle_done;
  reg  lo_any, hi_any;
  reg  state_valid_oh;

  // ---------------------------------------------------------------------------
  // 1) 2-FF asynchronous input synchronizer (always clocked at full clk rate)
  // ---------------------------------------------------------------------------
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      row_meta <= ROW_IDLE;
      row_sync <= ROW_IDLE;
    end else begin
      row_meta <= row;
      row_sync <= row_meta;
    end
  end

  assign row_norm      = ACTIVE_LOW_ROWS ? ~row_sync : row_sync;
  assign debounce_done = (debounce_cnt == DEB_MAX);
  assign settle_done   = (settle_cnt   == SET_MAX);

  // ---------------------------------------------------------------------------
  // 2) Parallel one-hot fault check (no carry chain: catches 0-hot & multi-hot)
  // ---------------------------------------------------------------------------
  always @(*) begin
    lo_any         = |state[3:0];
    hi_any         = |state[7:4];
    state_valid_oh = (is_onehot4(state[3:0]) && !hi_any) ||
                     (is_onehot4(state[7:4]) && !lo_any);
  end

  // Round-robin next column after release or bounce abort
  always @(*) begin
    case (col_select_r)
      4'b0001: next_col_state = ST_COL1;
      4'b0010: next_col_state = ST_COL2;
      4'b0100: next_col_state = ST_COL3;
      4'b1000: next_col_state = ST_COL0;
      default: next_col_state = ST_IDLE;
    endcase
  end

  // ---------------------------------------------------------------------------
  // 3) Next-state logic (reverse-case one-hot: 1 FF tested per branch)
  // ---------------------------------------------------------------------------
  always @(*) begin
    next_state = state;

    if (!col_drive || !state_valid_oh) begin
      next_state = ST_IDLE;
    end else begin
      case (1'b1)
        state[ST_IDLE_IDX]: begin
          next_state = ST_COL0;
        end

        state[ST_COL0_IDX]: begin
          if (scan_tick && settle_done)
            next_state = is_onehot4(row_norm) ? ST_DEBOUNCE : ST_COL1;
        end

        state[ST_COL1_IDX]: begin
          if (scan_tick && settle_done)
            next_state = is_onehot4(row_norm) ? ST_DEBOUNCE : ST_COL2;
        end

        state[ST_COL2_IDX]: begin
          if (scan_tick && settle_done)
            next_state = is_onehot4(row_norm) ? ST_DEBOUNCE : ST_COL3;
        end

        state[ST_COL3_IDX]: begin
          if (scan_tick && settle_done)
            next_state = is_onehot4(row_norm) ? ST_DEBOUNCE : ST_COL0;
        end

        state[ST_DEBOUNCE_IDX]: begin
          if (!is_onehot4(col_select_r) || !is_onehot4(latched_row))
            next_state = ST_IDLE;
          else if (row_norm != latched_row)
            // Continuous check on every clk: abort glitch, bounce low, or multi-key
            next_state = next_col_state;
          else if (deb_tick && debounce_done)
            next_state = ST_KEY_DETECTED;
        end

        state[ST_DETECTED_IDX]: begin
          next_state = ST_RELEASE_WAIT;
        end

        state[ST_RELEASE_IDX]: begin
          if (!is_onehot4(col_select_r))
            next_state = ST_IDLE;
          else if ((row_norm == 4'b0000) && deb_tick && debounce_done)
            next_state = next_col_state;
        end

        default: begin
          next_state = ST_IDLE;
        end
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // 4) Sequential state, registered Moore outputs, and hardware counters
  // ---------------------------------------------------------------------------
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state        <= ST_IDLE;
      col_select_r <= 4'b0000;
      latched_row  <= 4'b0000;
      key_code_r   <= 4'b0000;
      debounce_cnt <= DEB_ZERO;
      settle_cnt   <= SET_ZERO;
    end else begin
      state <= next_state;

      // Column driver (glitch-free Moore FF; doubles as latched active column)
      if (next_state[ST_DEBOUNCE_IDX]) begin
        if (!state[ST_DEBOUNCE_IDX]) begin
          col_select_r <= state[ST_COL3_IDX:ST_COL0_IDX];
          latched_row  <= row_norm;
        end
      end else if (!(next_state[ST_DETECTED_IDX] || next_state[ST_RELEASE_IDX])) begin
        col_select_r <= next_state[ST_COL3_IDX:ST_COL0_IDX];
      end

      // Capture binary matrix key code on the clock edge entering ST_KEY_DETECTED
      if (next_state[ST_DETECTED_IDX]) begin
        key_code_r <= {onehot4_to_bin(col_select_r), onehot4_to_bin(latched_row)};
      end

      // Shared press/release debounce counter paced by deb_tick
      if (state[ST_DEBOUNCE_IDX] && next_state[ST_DEBOUNCE_IDX]) begin
        if (deb_tick)
          debounce_cnt <= debounce_cnt + DEB_ONE;
      end else if (state[ST_RELEASE_IDX] && next_state[ST_RELEASE_IDX]) begin
        if (row_norm != 4'b0000)
          debounce_cnt <= DEB_ZERO;
        else if (deb_tick)
          debounce_cnt <= debounce_cnt + DEB_ONE;
      end else begin
        debounce_cnt <= DEB_ZERO;
      end

      // Column settle counter paced by scan_tick (flushes 2-FF sync + RC delay)
      if (|(state[ST_COL3_IDX:ST_COL0_IDX] & next_state[ST_COL3_IDX:ST_COL0_IDX])) begin
        if (scan_tick)
          settle_cnt <= settle_cnt + SET_ONE;
      end else begin
        settle_cnt <= SET_ZERO;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // 5) Pure Moore outputs (driven strictly by flip-flops)
  // ---------------------------------------------------------------------------
  assign col_select = ACTIVE_LOW_COLS ? ~col_select_r : col_select_r;
  assign key_code   = key_code_r;
  assign key_valid  = state[ST_DETECTED_IDX];

  // Drop-in 3-bit debug encoding via pure OR gates (no priority muxes)
  // COL0=000, COL1=001, COL2=010, COL3=011, DEB=100, DET=101, REL=110, IDLE=111
  always @(*) begin
    state_debug[2] = state[ST_DEBOUNCE_IDX] | state[ST_DETECTED_IDX] |
                     state[ST_RELEASE_IDX]  | state[ST_IDLE_IDX];
    state_debug[1] = state[ST_COL2_IDX]     | state[ST_COL3_IDX]     |
                     state[ST_RELEASE_IDX]  | state[ST_IDLE_IDX];
    state_debug[0] = state[ST_COL1_IDX]     | state[ST_COL3_IDX]     |
                     state[ST_DETECTED_IDX] | state[ST_IDLE_IDX];
  end

  // ---------------------------------------------------------------------------
  // 6) Simulation-only parameter & invariant checks (zero hardware cost)
  // ---------------------------------------------------------------------------
`ifndef SYNTHESIS
  initial begin
    if (DEBOUNCE_TICKS < 1) begin
      $display("ERROR: keypad_controller DEBOUNCE_TICKS (%0d) must be >= 1.", DEBOUNCE_TICKS);
      $finish;
    end
    if (SETTLE_TICKS < 3) begin
      $display("ERROR: keypad_controller SETTLE_TICKS (%0d) must be >= 3 for 2-FF sync.", SETTLE_TICKS);
      $finish;
    end
  end

  reg prev_key_valid;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      prev_key_valid <= 1'b0;
    end else begin
      prev_key_valid <= key_valid;
      if (!state_valid_oh)
        $display("ERROR [%0t]: FSM state is not one-hot: %b", $time, state);
      if (!((col_select_r == 4'b0000) || is_onehot4(col_select_r)))
        $display("ERROR [%0t]: col_select_r drove multiple columns: %b", $time, col_select_r);
      if (key_valid && !is_onehot4(col_select_r))
        $display("ERROR [%0t]: key_valid asserted with invalid column: %b", $time, col_select_r);
      if (prev_key_valid && key_valid)
        $display("ERROR [%0t]: key_valid stayed asserted for > 1 clock cycle.", $time);
    end
  end
`endif

endmodule
