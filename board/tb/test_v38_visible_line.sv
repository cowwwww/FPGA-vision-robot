`timescale 1ns/1ps
module test_v38_visible_line;
 logic clk=0;always #5 clk=~clk;
 logic arst=1,pulse=0,good=1,stop_event=0,release_event=1;
 logic [15:0] fid=0;
 logic [2:0] rows=3'b110,junction=3'b001;
 wire signed [15:0] motor_left,motor_right;wire inhibited;
 robot_core #(.FOLLOW_PROFILE(6),.SETTLED_CORNER(1),.RECOVERY_CREEP_CYCLES(64)) dut(
 .clk,.cam_clk(clk),.arst,.pixel_valid(1'b0),.sof(1'b0),.eof(1'b0),.frame_abort(1'b0),.gray(8'd0),.threshold(8'd128),.dark_line(1'b0),.x(9'd0),.y(8'd0),
 .stop_event,.release_event,.bypass(1'b0),.sensor_required(1'b0),.card_driving(1'b0),.distance_sample(1'b0),.distance_valid(1'b0),.distance_mm(16'd0),.motor_left,.motor_right,.inhibited);
 task frames(input integer n);
  repeat(n)begin fid=fid+1;pulse=1;@(negedge clk);pulse=0;repeat(15)@(negedge clk);end
 endtask
 task moving(input string name);
  if(inhibited || motor_left<0 || motor_right<0 || (motor_left==0 && motor_right==0))$fatal(1,"%s: inhibit=%b L=%0d R=%0d",name,inhibited,motor_left,motor_right);
 endtask
 initial begin
  force dut.debug_feature_valid=pulse;force dut.debug_frame_id=fid;force dut.debug_frame_good=good;
  force dut.debug_row_valid=rows;force dut.debug_junction=junction;force dut.debug_clipped=0;
  force dut.debug_centroids={9'd90,9'd90,9'd250};force dut.debug_counts={9'd40,9'd34,9'd40};
  force dut.debug_left_edges={9'd70,9'd73,9'd230};force dut.debug_right_edges={9'd109,9'd106,9'd269};
  repeat(5)@(negedge clk);arst=0;repeat(10)@(negedge clk);
  frames(6);moving("far reflection cannot block valid near/mid");
  rows=3'b010;junction=0;frames(20);moving("middle-only current line remains usable after 20 frames");
  // V39 user-authorized one-shot creep expires within 64 test clocks.
  rows=0;frames(6);if(motor_left!=0 || motor_right!=0)$fatal(1,"blank must stop after bounded creep");
  rows=3'b110;frames(6);moving("line returns without manual restart");
  good=0;frames(2);if(motor_left!=0 || motor_right!=0)$fatal(1,"bad camera frame must stop");
  good=1;frames(6);moving("valid frames recover");
  // Reproduce a completed corner's lock with the visible line still off-centre.
  force dut.corner_locked=1;@(negedge clk);release dut.corner_locked;
  frames(6);moving("off-centre valid near/mid releases corner lock");
  release_event=0;stop_event=1;@(negedge clk);#1;if(motor_left!=0 || motor_right!=0)$fatal(1,"stop event must stop");
  stop_event=0;frames(6);if(motor_left!=0 || motor_right!=0)$fatal(1,"manual stop must latch");
  release_event=1;frames(6);moving("manual release resumes");
  $display("PASS V38 visible near/mid line persistence, no-line recovery, camera fault and stop priority");$finish;
 end
 initial begin #100000;$fatal(1,"watchdog");end
endmodule
