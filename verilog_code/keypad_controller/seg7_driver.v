// -----------------------------------------------------------------------------
// seg7_driver.v
// Multiplexed 4-digit hexadecimal 7-segment display driver (single clock domain).
//
// Segment bit mapping (internal active-high):
//   seg[0]=A, seg[1]=B, seg[2]=C, seg[3]=D, seg[4]=E, seg[5]=F, seg[6]=G
//   Set ACTIVE_LOW_SEG=1 / ACTIVE_LOW_AN=1 for common-anode boards (e.g. Basys 3).
// -----------------------------------------------------------------------------
module seg7_driver #(
  parameter ACTIVE_LOW_SEG = 1'b1,
  parameter ACTIVE_LOW_AN  = 1'b1
) (
  input  wire        clk,
  input  wire        rst_n,
  input  wire        refresh_tick,  // e.g. 1 kHz pulse for ~250 Hz full-frame refresh
  input  wire [15:0] digits,        // {digit3[3:0], digit2, digit1, digit0}
  input  wire [3:0]  valid_mask,    // 1 = display digit, 0 = blank digit
  output wire [6:0]  seg,
  output wire [3:0]  an
);

  reg [3:0] an_r;        // Internal active-high one-hot digit select
  reg [6:0] seg_r;       // Internal active-high registered segment drive

  reg [3:0] next_an;
  reg [3:0] cur_nibble;
  reg       cur_valid;
  reg [6:0] next_seg;

  // One-hot digit rotation (pure barrel shift)
  always @(*) begin
    next_an = refresh_tick ? {an_r[2:0], an_r[3]} : an_r;
  end

  // One-hot mux for next digit value (aligned with next_an so outputs are registered)
  always @(*) begin
    case (next_an)
      4'b0001: begin cur_nibble = digits[3:0];   cur_valid = valid_mask[0]; end
      4'b0010: begin cur_nibble = digits[7:4];   cur_valid = valid_mask[1]; end
      4'b0100: begin cur_nibble = digits[11:8];  cur_valid = valid_mask[2]; end
      4'b1000: begin cur_nibble = digits[15:12]; cur_valid = valid_mask[3]; end
      default: begin cur_nibble = 4'h0;          cur_valid = 1'b0;          end
    endcase
  end

  // Hex-to-7-segment LUT ({G,F,E,D,C,B,A}, active-high)
  always @(*) begin
    if (!cur_valid) begin
      next_seg = 7'b000_0000;
    end else begin
      case (cur_nibble)
        4'h0: next_seg = 7'b011_1111;
        4'h1: next_seg = 7'b000_0110;
        4'h2: next_seg = 7'b101_1011;
        4'h3: next_seg = 7'b100_1111;
        4'h4: next_seg = 7'b110_0110;
        4'h5: next_seg = 7'b110_1101;
        4'h6: next_seg = 7'b111_1101;
        4'h7: next_seg = 7'b000_0111;
        4'h8: next_seg = 7'b111_1111;
        4'h9: next_seg = 7'b110_1111;
        4'hA: next_seg = 7'b111_0111;
        4'hB: next_seg = 7'b111_1100;
        4'hC: next_seg = 7'b011_1001;
        4'hD: next_seg = 7'b101_1110;
        4'hE: next_seg = 7'b111_1001;
        4'hF: next_seg = 7'b111_0001;
        default: next_seg = 7'b000_0000;
      endcase
    end
  end

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      an_r  <= 4'b0001;
      seg_r <= 7'b000_0000;
    end else begin
      an_r  <= next_an;
      seg_r <= next_seg;
    end
  end

  assign seg = ACTIVE_LOW_SEG ? ~seg_r : seg_r;
  assign an  = ACTIVE_LOW_AN  ? ~an_r  : an_r;

endmodule
