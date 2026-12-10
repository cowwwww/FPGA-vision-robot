`timescale 1ns/1ps
module test_v35_far_corner;
 logic clk=0;always #5 clk=~clk;
 logic arst=1;wire signed [15:0] motor_left,motor_right;wire inhibited;
 logic pulse=0;logic [15:0] fid=0;
 robot_core #(.FOLLOW_PROFILE(6),.SETTLED_CORNER(1)) dut(
  .clk(clk),.cam_clk(clk),.arst(arst),.pixel_valid(1'b0),.sof(1'b0),.eof(1'b0),.frame_abort(1'b0),
  .gray(8'd0),.threshold(8'd128),.dark_line(1'b0),.x(9'd0),.y(8'd0),
  .stop_event(1'b0),.release_event(1'b1),.bypass(1'b0),.sensor_required(1'b0),.card_driving(1'b0),
  .distance_sample(1'b0),.distance_valid(1'b0),.distance_mm(16'd0),.motor_left,.motor_right,.inhibited);
 initial begin
  // Feed the actual controller's vision boundary: a narrow incoming stem
  // centred at row180, with the bend still at rows120/60. No near side bar.
  force dut.debug_feature_valid=pulse;force dut.debug_frame_id=fid;
  force dut.debug_frame_good=1;force dut.debug_row_valid=3'b111;
  force dut.debug_junction=0;force dut.debug_clipped=0;
  force dut.debug_centroids={9'd160,9'd210,9'd260};
  force dut.debug_counts={9'd12,9'd12,9'd12};
  force dut.debug_left_edges={9'd154,9'd204,9'd254};
  force dut.debug_right_edges={9'd165,9'd215,9'd265};
  repeat(5) @(negedge clk);arst=0;repeat(10) @(negedge clk);
  repeat(6)begin fid=fid+1;pulse=1;@(negedge clk);pulse=0;repeat(15) @(negedge clk);end
  if(inhibited) $fatal(1,"valid ordinary bend unexpectedly inhibited");
  if(motor_left<0 || motor_right<0) $fatal(1,"distant bend triggered reverse/pivot before near bar");
  if(motor_left<=motor_right) $fatal(1,"right bend lost forward steering");
  $display("PASS ordinary far corner: forward arc, no premature pivot");$finish;
 end
endmodule

