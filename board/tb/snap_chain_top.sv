// Frame-grab chain bench top: raw camera bytes -> camera_to_qvga -> robot_core
// (board parameters) -> frame_snap_qvga, all on one clock. test_snap_chain.cpp
// drives the camera pins, makes the PC's request through the probes' simulation
// source and reads the snapshot memory back as tcl/grab_jtag.tcl would.
module snap_chain_top(
 input logic pclk,rst,href,vsync,bypass,dark_line,
 input logic [7:0] data,threshold,
 output logic snap_busy,snap_ready,feature_valid
);
 logic pixel_valid,sof,eof,frame_abort,frame_start;
 logic [7:0] gray;
 logic [8:0] x;
 logic [7:0] y;
 logic [8*32-1:0] snap_results;
 camera_to_qvga camera(.pclk,.reset(rst),.href,.vsync,.data,.pixel_valid,.sof,.eof,.frame_abort,
  .frame_start,.gray,.x,.y,.rgb565());
 robot_core #(.DISTANCE_TIMEOUT(15000000),.BASE_SPEED(154),.ROBUST_LINE(1),.HOLD_FRAMES(2),
  .HOLD_CYCLES(5000000),.ROW_FALLBACK(1)) core(
  .card_driving(1'b0),.hard_inhibited(),
  .cam_edges(),.cam_rows(),.clk(pclk),.cam_clk(pclk),.arst(rst),.pixel_valid,.sof,.eof,.frame_abort,.gray,.threshold,.dark_line,
  .x,.y,.stop_event(1'b0),.release_event(1'b0),.bypass,.sensor_required(1'b0),
  .distance_sample(1'b0),.distance_valid(1'b0),.distance_mm(16'b0),
  .motor_left(),.motor_right(),.inhibited(),.stopped(),.cdc_fault(),.nav_state(),
  .debug_feature_valid(feature_valid),.debug_frame_good(),.debug_row_valid(),.debug_junction(),
  .debug_centroids(),.debug_counts(),.debug_frame_id(),.snap_results);
 frame_snap_qvga #(.N_RESULTS(8)) snap(.pclk,.reset(rst),.frame_start,.px_valid(pixel_valid),.grey(gray),
  .x,.y,.results(snap_results),.trigger(1'b0),.busy(snap_busy),.ready(snap_ready));
endmodule
