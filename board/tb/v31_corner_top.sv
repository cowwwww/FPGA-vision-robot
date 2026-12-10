module v31_corner_top #(parameter integer FOLLOW_PROFILE=6,HOLD_FRAMES=0)(
 input logic bypass,clk,arst,pixel_valid,sof,eof,frame_abort,dark_line,stop_event,release_event,
 input logic card_driving,
 input logic sensor_required,distance_sample,distance_valid,
 input logic [15:0] distance_mm,
 input logic [7:0] gray,threshold,y,
 input logic [8:0] x,
 output wire [1:0] phase,
 output wire trim_active,locked,
 output wire [20:0] capture_age,
 output wire feature_valid,frame_good,inhibited,hard_inhibited,corner_active,
 output wire [2:0] row_valid,junction,
 output wire [26:0] centroids,counts,
 output wire [3:0] nav_state,
 output wire signed [15:0] motor_left,motor_right
);
 robot_core #(.SETTLED_CORNER(1),.CORNER_CAPTURE_MIN_CYCLES(100000),.CORNER_SETTLE_CYCLES(200000),.CORNER_TRIM_CYCLES(80000),.CORNER_PIVOT_MAX_CYCLES(1500000),.CORNER_APPROACH_CYCLES(100000),.CORNER_MIN_CYCLES(100000),.CORNER_TIMEOUT_CYCLES(2000000),.FRAME_TIMEOUT(200000),.FOLLOW_PROFILE(FOLLOW_PROFILE),.HOLD_FRAMES(HOLD_FRAMES),.ROBUST_LINE(1),.BASE_SPEED(154),.ROW_FALLBACK(1)) core(
  .card_driving(card_driving),.cam_edges(),.cam_rows(),.clk,.cam_clk(clk),.arst,.pixel_valid,.sof,.eof,.frame_abort,.gray,.threshold,.dark_line,.x,.y,
  .stop_event,.release_event,.bypass,.sensor_required,
  .distance_sample,.distance_valid,.distance_mm,
  .motor_left,.motor_right,.inhibited,.stopped(),.cdc_fault(),.hard_inhibited,.nav_state,
  .debug_feature_valid(feature_valid),.debug_frame_good(frame_good),.debug_row_valid(row_valid),
  .debug_junction(junction),.debug_centroids(centroids),.debug_counts(counts),.debug_frame_id(),.snap_results());
 assign phase=core.corner_phase; assign trim_active=core.corner_trim; assign locked=core.corner_locked; assign capture_age=core.corner_capture_age;
 assign corner_active=core.corner_active;
endmodule
