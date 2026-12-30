// -----------------------------------------------------------------------------
// key_decoder.v
// Pure combinational LUT mapping raw {col[1:0], row[1:0]} matrix codes to
// standard 4x4 keypad hex values and ASCII characters.
//
// Physical keypad legend:
//   Row 0: 1  2  3  A
//   Row 1: 4  5  6  B
//   Row 2: 7  8  9  C
//   Row 3: *  0  #  D
//   (hex_code maps '*' -> 4'hE and '#' -> 4'hF)
// -----------------------------------------------------------------------------
module key_decoder (
  input  wire [3:0] raw_code,   // {col_idx[1:0], row_idx[1:0]}
  output reg  [3:0] hex_code,
  output reg  [7:0] ascii_code
);

  always @(*) begin
    case (raw_code)
      // Column 0
      4'b00_00: begin hex_code = 4'h1; ascii_code = 8'h31; end // '1'
      4'b00_01: begin hex_code = 4'h4; ascii_code = 8'h34; end // '4'
      4'b00_10: begin hex_code = 4'h7; ascii_code = 8'h37; end // '7'
      4'b00_11: begin hex_code = 4'hE; ascii_code = 8'h2A; end // '*'

      // Column 1
      4'b01_00: begin hex_code = 4'h2; ascii_code = 8'h32; end // '2'
      4'b01_01: begin hex_code = 4'h5; ascii_code = 8'h35; end // '5'
      4'b01_10: begin hex_code = 4'h8; ascii_code = 8'h38; end // '8'
      4'b01_11: begin hex_code = 4'h0; ascii_code = 8'h30; end // '0'

      // Column 2
      4'b10_00: begin hex_code = 4'h3; ascii_code = 8'h33; end // '3'
      4'b10_01: begin hex_code = 4'h6; ascii_code = 8'h36; end // '6'
      4'b10_10: begin hex_code = 4'h9; ascii_code = 8'h39; end // '9'
      4'b10_11: begin hex_code = 4'hF; ascii_code = 8'h23; end // '#'

      // Column 3
      4'b11_00: begin hex_code = 4'hA; ascii_code = 8'h41; end // 'A'
      4'b11_01: begin hex_code = 4'hB; ascii_code = 8'h42; end // 'B'
      4'b11_10: begin hex_code = 4'hC; ascii_code = 8'h43; end // 'C'
      4'b11_11: begin hex_code = 4'hD; ascii_code = 8'h44; end // 'D'

      default:  begin hex_code = 4'h0; ascii_code = 8'h00; end
    endcase
  end

endmodule
