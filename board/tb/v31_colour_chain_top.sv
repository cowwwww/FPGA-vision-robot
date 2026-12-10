// Real physical RGB565 -> command mapping -> card and stop detectors.
module v31_colour_chain_top(
 input logic clk,reset,valid_in,sof_in,eof_in,abort_in,
 input logic [8:0] x_in,input logic [7:0] y_in,gray_in,
 input logic [15:0] rgb_in,
 output logic [2:0] card,output logic stop_target,result_valid,good,
 output logic [15:0] command_rgb,output logic [7:0] track_gray);
 wire pixel_valid,sof,eof,frame_abort;
 wire [8:0] x;
 wire [7:0] y,gray;
 wire [3:0] learned;
 wire junction_near;
 wire [2:0] branches;
 marker_stream #(.COMMAND_MAP(1)) stream(.clk,.reset,.valid_in,.sof_in,.eof_in,.abort_in,
  .teach(1'b0),.enable(1'b1),.slot(2'b0),.x_in,.y_in,.gray_in,.rgb_in,
  .edges({{3{9'd163}},{3{9'd156}}}),.valid_rows(3'b111),
  .learned,.pixel_valid,.sof,.eof,.frame_abort,
  .x,.y,.gray,.track_gray,.marker_rgb(command_rgb));
 direction_card #(.WIDE_ROI(1)) direction(.clk,.reset,.pixel_valid,.sof,.eof,.frame_abort,
  .x,.y,.rgb565(command_rgb),.card);
 // The historical port name red_target means canonical STOP here.
 mission_vision #(.TILED_STOP(1)) mission(.clk,.reset,.pixel_valid,.sof,.eof,.frame_abort,
  .gray,.rgb565(command_rgb),.x,.y,.thresholds(24'h808080),
  .result_valid,.good,.red_target(stop_target),.junction_near,.branches);
endmodule
