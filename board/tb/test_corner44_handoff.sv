`timescale 1ns/1ps
module test_corner44_handoff;
 logic clk=0; always #5 clk=~clk;
 logic arst=1,pulse=0,good=1,stop_event=0,release_event=1;
 logic [15:0] fid=0;
 logic [2:0] rows=7,junction=0;
 logic [26:0] centres,counts,los,his;
 wire signed [15:0] motor_left,motor_right; wire inhibited;
 robot_core #(.FOLLOW_PROFILE(6),.SETTLED_CORNER(1),.FRAME_TIMEOUT(512),
 .CORNER_APPROACH_CYCLES(96),.CORNER_CAPTURE_MIN_CYCLES(32),
 .CORNER_SETTLE_CYCLES(48),.CORNER_TRIM_CYCLES(32),
 .CORNER_PIVOT_MAX_CYCLES(1800),.CORNER_TIMEOUT_CYCLES(3000)) dut(
 .clk,.cam_clk(clk),.arst,.pixel_valid(1'b0),.sof(1'b0),.eof(1'b0),.frame_abort(1'b0),
 .gray(8'd0),.threshold(8'd128),.dark_line(1'b0),.x(9'd0),.y(8'd0),
 .stop_event,.release_event,.bypass(1'b0),.sensor_required(1'b0),.card_driving(1'b0),
 .distance_sample(1'b0),.distance_valid(1'b0),.distance_mm(16'd0),.motor_left,.motor_right,.inhibited,
 .stopped(),.cdc_fault(),.hard_inhibited(),.nav_state(),.debug_feature_valid(),.debug_frame_good(),
 .debug_row_valid(),.debug_junction(),.debug_centroids(),.debug_counts(),.debug_frame_id(),.cam_edges(),.cam_rows(),.snap_results());
 task frames(input integer n);
  repeat(n)begin @(negedge clk);fid++;pulse=1;@(negedge clk);pulse=0;repeat(14)@(negedge clk);end
 endtask
 task stripe(input integer nearx,midx,farx,input logic [2:0] mask);
  rows=mask;junction=0;centres={9'(nearx),9'(midx),9'(farx)};counts={9'd20,9'd20,9'd20};
  los={9'(nearx-10),9'(midx-10),9'(farx-10)};his={9'(nearx+9),9'(midx+9),9'(farx+9)};
 endtask
 task begin_turn(input logic rightward);
  arst=1;good=1;stop_event=0;release_event=1;stripe(160,160,160,7);
  repeat(5)@(negedge clk);arst=0;repeat(10)@(negedge clk);frames(6);
  // A side bar reaches far/middle, then near. Do not start pivoting early.
  counts={9'd20,9'd151,9'd151};
  if(rightward)begin los={9'd150,9'd150,9'd150};his={9'd169,9'd300,9'd300};end
  else begin los={9'd150,9'd19,9'd19};his={9'd169,9'd169,9'd169};end
  frames(4);
  if(!dut.corner_active || dut.corner_phase!=0 || motor_left<0 || motor_right<0)$fatal(1,"distant branch must retain stem approach");
  counts={9'd151,9'd151,9'd151};
  if(rightward)begin los={9'd150,9'd150,9'd150};his={9'd300,9'd300,9'd300};end
  else begin los={9'd19,9'd19,9'd19};his={9'd169,9'd169,9'd169};end
  frames(1);
  if(dut.corner_phase!=1)$fatal(1,"near side bar must begin axle advance");
  frames(3);if(dut.corner_phase!=1)$fatal(1,"pivot before axle advance budget");
  frames(5);if(dut.corner_phase!=2)$fatal(1,"corner must start pivot");
  rows=0;counts=0;los=0;his=0;frames(4);
  if(rightward ? !(motor_left>0 && motor_right<0):!(motor_left<0 && motor_right>0))$fatal(1,"wrong pivot direction");
 endtask
 task recover_case(input logic rightward,input logic [2:0] mask,input logic slanted);
  begin_turn(rightward);
  if(rightward)stripe(slanted ? 195:240,240,270,mask);
  else stripe(slanted ? 125:80,80,50,mask);
  frames(12);
  if(dut.corner_active || dut.corner_locked || inhibited || motor_left<0 || motor_right<0 || (motor_left==0 && motor_right==0))
   $fatal(1,"visible off-centre outgoing line did not resume: right%0d mask%b phase%0d active%b L%0d R%0d",rightward,mask,dut.corner_phase,dut.corner_active,motor_left,motor_right);
 endtask
 initial begin
  force dut.debug_feature_valid=pulse;force dut.debug_frame_id=fid;force dut.debug_frame_good=good;
  force dut.debug_row_valid=rows;force dut.debug_junction=junction;force dut.debug_clipped=0;
  force dut.debug_centroids=centres;force dut.debug_counts=counts;
  force dut.debug_left_edges=los;force dut.debug_right_edges=his;
  recover_case(1,3'b110,0);recover_case(0,3'b110,0);
  recover_case(1,3'b110,1);recover_case(0,3'b110,1);
  recover_case(1,3'b010,0);recover_case(0,3'b010,0);
  recover_case(1,3'b100,0);recover_case(0,3'b100,0);
  begin_turn(1);stripe(240,240,270,3'b110);frames(1);
  rows=0;frames(12);if(!dut.corner_active || motor_left!=0 || motor_right!=0)$fatal(1,"captured blank must remain stopped");
  stripe(240,240,270,3'b001);frames(5);if(!dut.corner_active || motor_left!=0 || motor_right!=0)$fatal(1,"far-only reflection cannot release capture");
  stripe(240,240,270,3'b110);junction=7;frames(5);if(!dut.corner_active || motor_left!=0 || motor_right!=0)$fatal(1,"ambiguous frame cannot release capture");
  junction=0;frames(1);rows=0;frames(1);stripe(240,240,270,3'b110);frames(1);
  if(!dut.corner_active)$fatal(1,"interrupted observations cannot release capture");
  good=0;frames(1);if(motor_left!=0 || motor_right!=0)$fatal(1,"camera failure must stop");
  begin_turn(1);rows=0;frames(130);
  if(!dut.corner_locked || dut.corner_active || motor_left!=0 || motor_right!=0)$fatal(1,"blank pivot deadline must lock and stop");
  stripe(240,240,270,3'b100);frames(1);
  if(!dut.corner_locked)$fatal(1,"one near-row flash cannot unlock deadline");
  frames(5);
  if(dut.corner_locked || inhibited || motor_left<0 || motor_right<0 || (motor_left==0 && motor_right==0))$fatal(1,"fresh near-row stripe must recover after deadline");
  begin_turn(0);release_event=0;stop_event=1;#1;
  if(motor_left!=0 || motor_right!=0)$fatal(1,"emergency stop must cut pivot");
  $display("PASS 44 mirrored ordinary corners: approach timing, offset/slanted/single-row handoff, blank/far/ambiguous/fault/stop rejection");$finish;
 end
 initial begin #1000000;$fatal(1,"watchdog");end
endmodule
