`timescale 1ns/1ps
module test_visible_turn_recovery;
 logic clk=0;always #5 clk=~clk;
 logic reset=1,enable=1,stopped=0,fault=0,frame_event=0,good=1,red=0,near_bar=0,centered=0;
 logic turn_line=0;logic [8:0] turn_position=160;logic signed [15:0] turn_error=0;
 logic [2:0] branches=5,card=0;logic [127:0] branch_geometry=0;
 logic signed [15:0] follow_left=50,follow_right=100;
 wire signed [15:0] left,right;wire inhibit;wire [3:0] state;wire [2:0] choice;wire [7:0] visits;
 card_maze #(.CLKS_PER_MS(1),.GUIDED_BRANCH(1)) dut(.*);
 integer positive_pivots,negative_pivots;
 task frame;
  @(negedge clk);branch_geometry[15:0]=branch_geometry[15:0]+1;frame_event=1;
  @(negedge clk);frame_event=0;repeat(19)@(negedge clk);
 endtask
 task start(input logic [2:0] direction,input logic close_fork);
  reset=1;repeat(4)@(negedge clk);reset=0;card=direction;good=1;red=0;fault=0;stopped=0;
  turn_line=0;centered=0;branch_geometry=0;branches=5;
  branch_geometry[31:30]=3;branch_geometry[25:24]=3;
  branch_geometry[40:32]=40;branch_geometry[48:41]=40;branch_geometry[57:49]=155;branch_geometry[65:58]=200;
  branch_geometry[74:66]=280;branch_geometry[82:75]=40;branch_geometry[91:83]=165;branch_geometry[99:92]=200;
  branch_geometry[108:100]=160;branch_geometry[116:109]=close_fork ? 180:80;
  repeat(6)frame();card=0;
  if(choice!=direction || visits!=1)$fatal(1,"colour did not commit");
 endtask
 task lose;
  branch_geometry[31:24]=0;branches=0;positive_pivots=0;negative_pivots=0;
 endtask
 task loss_frame;
  frame();
  if(left>0 && right>0)$fatal(1,"blind forward on missing selected line");
  if(left>0 && right<0)positive_pivots=positive_pivots+1;
  if(left<0 && right>0)negative_pivots=negative_pivots+1;
 endtask
 initial begin
  start(4,1);lose();turn_line=1;centered=0;turn_position=220;turn_error=60;
  follow_left=100;follow_right=40;repeat(22)frame();
  if(state!=1 || choice!=0 || inhibit || left!=100 || right!=40)
   $fatal(1,"visible off-centre right line must resume ordinary corrective following");
  start(1,1);lose();turn_line=1;centered=0;turn_position=100;turn_error=-60;
  follow_left=40;follow_right=100;repeat(22)frame();
  if(state!=1 || choice!=0 || inhibit || left!=40 || right!=100)
   $fatal(1,"visible off-centre left line must resume ordinary corrective following");
  start(4,0);lose();turn_line=1;centered=0;repeat(90)frame();
  if(state==1 || choice!=4 || !inhibit)$fatal(1,"incoming line must not cancel unstarted turn");
  start(4,1);lose();repeat(90)frame();
  if(state!=4 || choice!=4 || !inhibit)$fatal(1,"blank ground must still stop");
  turn_line=1;centered=0;repeat(2)frame();turn_line=0;frame();
  turn_line=1;repeat(4)frame();if(state==1)$fatal(1,"broken evidence handed off early");
  frame();frame();if(state!=1)$fatal(1,"visible line cannot recover parked turn without centering");
  $display("PASS visible off-centre left/right handoff, blank hold, APPROACH guard, consecutive evidence");$finish;
 end
 initial begin #1000000;$fatal(1,"watchdog");end
endmodule
