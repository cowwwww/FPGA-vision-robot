// Algorithm loop at 2 MHz. Pixel pins and UART timing use the full board test.
module fast_top(
 input logic clk,reset,pixel_valid,sof,eof,release_event,range_sample,
 input logic [8:0] x,
 input logic [7:0] y,gray,
 input logic [15:0] rgb565,range_mm,
 output wire signed [15:0] left,right,
 output wire inhibit,
 output wire [3:0] state,nav_state,
 output wire [7:0] depth,visits,
 output wire returning,
 output wire [2:0] rows,branches,
 output wire [26:0] centres
);
 wire signed [15:0] follow_left,follow_right;
 wire core_inhibit,stopped,fault,feature_valid,frame_good;
 wire [255:0] snap;
 robot_core #(.FOLLOW_PROFILE(4),.FRAME_TIMEOUT(100000),.DISTANCE_TIMEOUT(600000),.BASE_SPEED(154),
  .ROBUST_LINE(1),.HOLD_FRAMES(2),.HOLD_CYCLES(200000),.ROW_FALLBACK(1)) core(
  .card_driving(1'b0),.hard_inhibited(),
  .cam_edges(),.cam_rows(),.clk,.cam_clk(clk),.arst(reset),.pixel_valid,.sof,.eof,.frame_abort(1'b0),.gray,
  .threshold(8'd0),.dark_line(1'b0),.x,.y,.stop_event(1'b0),.release_event,
  .bypass(1'b1),.sensor_required(1'b0),.distance_sample(range_sample),
  .distance_valid(1'b1),.distance_mm(range_mm),.motor_left(follow_left),.motor_right(follow_right),
  .inhibited(core_inhibit),.stopped,.cdc_fault(fault),.nav_state,
  .debug_feature_valid(feature_valid),.debug_frame_good(frame_good),.debug_row_valid(rows),
  .debug_junction(),.debug_centroids(centres),.debug_counts(),.debug_frame_id(),.snap_results(snap));
 assign left=follow_left,right=follow_right,inhibit=core_inhibit,state=nav_state,depth=0,visits=0,returning=0,branches=0;
endmodule
