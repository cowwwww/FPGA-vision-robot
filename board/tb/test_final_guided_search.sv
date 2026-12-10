`timescale 1ns/1ps
module test_final_guided_search;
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
  // Regressions: v39 clears the chosen colour; v40 drives forward forever.
  start(4,1);lose();repeat(60)loss_frame();
  if(choice!=4 || visits!=1)$fatal(1,"lost colour during bounded search");
  if(positive_pivots==0 || negative_pivots==0)$fatal(1,"missing two-sided search");
  repeat(30)loss_frame();
  if(!inhibit || left!=0 || right!=0 || choice!=4)$fatal(1,"no stationary bounded recovery");
  repeat(400)loss_frame();if(left!=0 || right!=0)$fatal(1,"search repeated on blank ground");
  turn_line=1;centered=1;repeat(2)frame();
  if(state==1)$fatal(1,"transient line handed off");
  turn_line=0;frame();turn_line=1;repeat(4)frame();
  if(state==1)$fatal(1,"nonconsecutive recovery handed off");
  repeat(3)frame();if(state!=1 || choice!=0)$fatal(1,"stable outgoing line did not recover");
  start(1,0);lose();turn_line=1;centered=1;repeat(90)frame();
  if(choice!=1 || state==1 || !inhibit)$fatal(1,"incoming stem cancelled selected colour");
  start(1,1);lose();repeat(12)loss_frame();
  good=0;repeat(3)@(negedge clk);if(!inhibit || left!=0 || right!=0)$fatal(1,"bad camera did not brake");
  good=1;red=1;repeat(3)@(negedge clk);if(!inhibit || left!=0 || right!=0 || state!=5)$fatal(1,"green stop lost priority");
  start(4,1);lose();repeat(12)loss_frame();fault=1;repeat(3)@(negedge clk);
  if(!inhibit || left!=0 || right!=0 || state!=6)$fatal(1,"fault lost priority");
  start(4,1);lose();repeat(14)loss_frame();repeat(250)@(negedge clk);
  if(!inhibit || left!=0 || right!=0)$fatal(1,"stale camera allowed search pulse");
  start(4,1);lose();repeat(12)loss_frame();stopped=1;repeat(3)@(negedge clk);
  if(!inhibit || left!=0 || right!=0)$fatal(1,"manual stop lost priority during search");
  stopped=0;
  // Valid geometry still has an overall transaction limit.
  start(4,0);repeat(410)frame();if(!inhibit || left!=0 || right!=0)$fatal(1,"transaction deadline not bounded");
  $display("PASS FINAL guided search bounded, both sides, retained colour, stable handoff, stop priority and deadline");$finish;
 end
 initial begin #1000000;$fatal(1,"watchdog");end
endmodule
