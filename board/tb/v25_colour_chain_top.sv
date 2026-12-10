// Exercise actual RGB565 input through the registered colour stream.
module v25_colour_chain_top(
 input logic clk,reset,valid_in,sof_in,eof_in,abort_in,
 input logic [8:0] x_in,input logic [7:0] y_in,gray_in,
 input logic [15:0] rgb_in,
 output logic [2:0] card,output logic red_target,result_valid,good);
 wire pixel_valid,sof,eof,frame_abort;
 wire [8:0] x;
 wire [7:0] y,gray,track_gray;
 wire [15:0] marker_rgb;
 wire [3:0] learned;
 wire junction_near;
 wire [2:0] branches;
 marker_stream stream(.clk,.reset,.valid_in,.sof_in,.eof_in,.abort_in,
  .teach(1'b0),.enable(1'b1),.slot(2'b0),.x_in,.y_in,.gray_in,.rgb_in,
  .edges(54'b0),.valid_rows(3'b0),.learned,.pixel_valid,.sof,.eof,.frame_abort,
  .x,.y,.gray,.track_gray,.marker_rgb);
 direction_card #(.WIDE_ROI(1)) direction(.clk,.reset,.pixel_valid,.sof,.eof,.frame_abort,
  .x,.y,.rgb565(marker_rgb),.card);
 mission_vision mission(.clk,.reset,.pixel_valid,.sof,.eof,.frame_abort,
  .gray(gray),.rgb565(marker_rgb),.x,.y,.thresholds(24'h808080),
  .result_valid,.good,.red_target,.junction_near,.branches);
endmodule

