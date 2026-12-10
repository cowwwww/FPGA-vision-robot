`timescale 1ns/1ps
module test_final_search;
 logic clk=0;always #5 clk=~clk;
 logic arst=1,pulse=0,good=1,stop_event=0,release_event=1,card_driving=0;
 logic [15:0] fid=0;logic [2:0] rows=0,junction=0;
 logic [26:0] centres={9'd160,9'd160,9'd160};
 wire signed [15:0] motor_left,motor_right;wire inhibited;
 integer first_sign=0,signs=0;logic audit_loss=0,braked=0;integer previous_sign=0;
 robot_core #(.FOLLOW_PROFILE(6),.SETTLED_CORNER(1),.RECOVERY_CREEP_CYCLES(64),.FRAME_TIMEOUT(512)) dut(
 .clk,.cam_clk(clk),.arst,.pixel_valid(1'b0),.sof(1'b0),.eof(1'b0),.frame_abort(1'b0),.gray(8'd0),.threshold(8'd128),.dark_line(1'b0),.x(9'd0),.y(8'd0),.stop_event,.release_event,.bypass(1'b0),.sensor_required(1'b0),.card_driving,.distance_sample(1'b0),.distance_valid(1'b0),.distance_mm(16'd0),.motor_left,.motor_right,.inhibited,
 .stopped(),.cdc_fault(),.hard_inhibited(),.nav_state(),.debug_feature_valid(),.debug_frame_good(),.debug_row_valid(),.debug_junction(),.debug_centroids(),.debug_counts(),.debug_frame_id(),.cam_edges(),.cam_rows(),.snap_results());
 task zero(input string why);
  if(motor_left!=0 || motor_right!=0)$fatal(1,"%s L%0d R%0d",why,motor_left,motor_right);
 endtask
 task tick;
  @(negedge clk);#1;
  if(audit_loss)begin
   if(motor_left==0 && motor_right==0)braked=1;
   else begin
    if(!((motor_left==180 && motor_right== -180)||(motor_left== -180 && motor_right==180)))
     $fatal(1,"lost-line recovery must only brake or pivot, L%0d R%0d",motor_left,motor_right);
    if(first_sign==0)first_sign=motor_left>0 ? 1:-1;
    if(previous_sign!=0 && previous_sign!=(motor_left>0 ? 1:-1) && !braked)$fatal(1,"direction reversal needs brake interval");
    previous_sign=motor_left>0 ? 1:-1;braked=0;
    signs=signs | (motor_left>0 ? 1:2);
   end
  end
 endtask
 task frames(input integer n);
  repeat(n)begin fid=fid+1;pulse=1;tick();pulse=0;repeat(15)tick();end
 endtask
 task reset_core;
  audit_loss=0;arst=1;rows=0;junction=0;good=1;card_driving=0;stop_event=0;release_event=1;
  repeat(5)tick();arst=0;repeat(10)tick();frames(2);
 endtask
 task arm(input integer position);
  audit_loss=0;rows=3'b110;junction=0;centres={9'(position),9'(position),9'(position)};frames(8);
  if(inhibited || motor_left<0 || motor_right<0 || (motor_left==0 && motor_right==0))$fatal(1,"fresh paired line must follow");
 endtask
 task lose;
  rows=0;first_sign=0;previous_sign=0;signs=0;braked=0;
  fid=fid+1;pulse=1;tick();pulse=0;audit_loss=1;zero("loss begins with brake");
 endtask
 task bounded_search(input integer expected_sign);
  lose();repeat(6)frames(1);
  if(first_sign!=expected_sign || signs!=3)$fatal(1,"search must try remembered side then opposite: first%0d signs%0d",first_sign,signs);
  zero("search deadline must stop");frames(12);zero("blank ground must not retrigger");
 endtask
 initial begin
  force dut.debug_feature_valid=pulse;force dut.debug_frame_id=fid;force dut.debug_frame_good=good;force dut.debug_row_valid=rows;
  force dut.debug_junction=junction;force dut.debug_clipped=0;
  force dut.debug_centroids=centres;force dut.debug_counts={9'd20,9'd20,9'd20};
  force dut.debug_left_edges={9'd150,9'd150,9'd150};force dut.debug_right_edges={9'd169,9'd169,9'd169};
  reset_core();frames(20);zero("blank startup cannot move");
  arm(190);bounded_search(1);
  rows=3'b110;frames(1);zero("single-frame flicker cannot resume forward");rows=0;frames(10);zero("single-frame flicker cannot rearm search");
  rows=3'b110;frames(4);zero("four fresh frames cannot release recovery hold");audit_loss=0;frames(2);
  if(inhibited || motor_left<0 || motor_right<0 || (motor_left==0 && motor_right==0))$fatal(1,"stable line must resume following");
  arm(130);bounded_search(-1);
  arm(190);lose();repeat(7)tick();rows=3'b110;centres={9'd130,9'd130,9'd130};frames(1);
  rows=0;fid=fid+1;pulse=1;tick();pulse=0;#1;
  if(motor_left!= -180 || motor_right!=180)$fatal(1,"one-frame opposite-side flash must not reverse remembered search direction L%0d R%0d age%0d active%b hold%b dir%b",motor_left,motor_right,dut.search_age,dut.search_active,dut.search_hold,dut.search_direction_right);
  frames(10);zero("flicker during search cannot extend deadline");
  arm(190);lose();repeat(7)tick();if(motor_left==0)$fatal(1,"fault fixture must be pivoting");good=0;#1;zero("bad camera frame cuts search immediately");frames(2);good=1;frames(8);zero("fault clears search arm");
  arm(190);lose();repeat(7)tick();if(motor_left==0)$fatal(1,"stop fixture must be pivoting");release_event=0;stop_event=1;#1;zero("stop event cuts search immediately");frames(2);stop_event=0;frames(8);zero("stop remains latched");
  release_event=1;arm(190);lose();repeat(7)tick();if(motor_left==0)$fatal(1,"card fixture must be pivoting");card_driving=1;#1;zero("card ownership cuts search immediately");frames(2);card_driving=0;frames(8);zero("card ownership cancels search arm");
  arm(190);junction=7;rows=0;frames(2);junction=0;frames(8);zero("ambiguous fork must not launch ordinary search");
  reset_core();rows=3'b010;frames(10);rows=0;frames(10);zero("single-row tracking cannot arm blind search");
  $display("PASS FINAL bounded search directions, brake intervals, deadline, no flicker/retrigger, stable reacquisition and fault/stop/card gates");$finish;
 end
 initial begin #1000000;$fatal(1,"watchdog");end
endmodule
