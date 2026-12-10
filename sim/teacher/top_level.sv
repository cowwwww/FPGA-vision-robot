// Use the same board design as the real robot.
module top_level(
 input wire CLOCK_50,
 input wire [3:0] KEY,
 input wire [9:0] SW,
 output wire [9:0] LEDR,
 output wire [6:0] HEX0,HEX1,HEX2,HEX3,HEX4,HEX5,
 inout wire [35:0] GPIO_1,
 input wire IRDA_RXD,
 output wire VGA_CLK,VGA_HS,VGA_VS,VGA_BLANK_N,VGA_SYNC_N,
 output wire [7:0] VGA_R,VGA_G,VGA_B
);
 robot_board robot(.*);
endmodule
