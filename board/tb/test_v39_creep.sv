`timescale 1ns/1ps
module test_v39_creep;
 logic clk=0;always #5 clk=~clk;
 logic arst=1,pulse=0,good=1,stop_event=0,release_event=1,card_driving=0;
 logic [15:0] fid=0;logic [2:0] rows=0;
 wire signed [15:0] motor_left,motor_right;wire inhibited;
 robot_core #(.FOLLOW_PROFILE(6),.SETTLED_CORNER(1),.RECOVERY_CREEP_CYCLES(64)) dut(
 .clk,.cam_clk(clk),.arst,.pixel_valid(1'b0),.sof(1'b0),.eof(1'b0),.frame_abort(1'b0),.gray(8'd0),.threshold(8'd128),.dark_line(1'b0),.x(9'd0),.y(8'd0),.stop_event,.release_event,.bypass(1'b0),.sensor_required(1'b0),.card_driving,.distance_sample(1'b0),.distance_valid(1'b0),.distance_mm(16'd0),.motor_left,.motor_right,.inhibited);
 task frames(input integer n);
  repeat(n)begin fid=fid+1;pulse=1;@(negedge clk);pulse=0;repeat(15)@(negedge clk);end
 endtask
 task zero(input string why);
  if(motor_left!=0 || motor_right!=0)$fatal(1,"%s L%0d R%0d",why,motor_left,motor_right);
 endtask
 task arm;rows=3'b110;frames(6);endtask
 task lose;rows=0;frames(1);if(motor_left!=44 || motor_right!=44 || !dut.recovery_creep)$fatal(1,"lost line must trigger one 44/44 creep");endtask
 initial begin
  force dut.debug_feature_valid=pulse;force dut.debug_frame_id=fid;force dut.debug_frame_good=good;force dut.debug_row_valid=rows;
  force dut.debug_junction=0;force dut.debug_clipped=0;
  force dut.debug_centroids={9'd160,9'd160,9'd160};force dut.debug_counts={9'd20,9'd20,9'd20};
  force dut.debug_left_edges={9'd150,9'd150,9'd150};force dut.debug_right_edges={9'd169,9'd169,9'd169};
  repeat(5)@(negedge clk);arst=0;repeat(10)@(negedge clk);
  frames(6);zero("blank startup cannot creep");
  arm();lose();frames(5);zero("creep must expire within 64 clocks");frames(20);zero("blank cannot retrigger");
  arm();lose();rows=3'b110;frames(1);if(dut.recovery_creep)$fatal(1,"visible line must end creep");
  arm();lose();good=0;#1;zero("camera fault cuts creep immediately");frames(2);good=1;
  arm();lose();release_event=0;stop_event=1;#1;zero("hard stop cuts creep immediately");frames(2);stop_event=0;frames(6);zero("hard stop remains latched");
  release_event=1;arm();card_driving=1;rows=0;frames(1);if(dut.recovery_creep)$fatal(1,"card owner must block creep");card_driving=0;
  $display("PASS V39 bounded one-shot creep, no repeat on blank, line reacquisition, camera fault and hard stop");$finish;
 end
 initial begin #100000;$fatal(1,"watchdog");end
endmodule
