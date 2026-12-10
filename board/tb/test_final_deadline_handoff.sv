`timescale 1ns/1ps
module test_final_deadline_handoff;
 logic clk=0;always #5 clk=~clk;
 logic reset=1,enable=1,stopped=0,fault=0,frame_event=0,good=1,red=0,near_bar=0,centered=0;
 logic turn_line=0;logic [8:0] turn_position=160;logic signed [15:0] turn_error=0;
 logic [2:0] branches=5,card=0;logic [127:0] branch_geometry=0;
 logic signed [15:0] follow_left=80,follow_right=80;
 wire signed [15:0] left,right;wire inhibit;wire [3:0] state;wire [2:0] choice;wire [7:0] visits;
 card_maze #(.CLKS_PER_MS(1),.GUIDED_BRANCH(1)) dut(.*);
 task frame;
  @(negedge clk);branch_geometry[15:0]=branch_geometry[15:0]+1;frame_event=1;
  @(negedge clk);frame_event=0;repeat(19)@(negedge clk);
 endtask
 task start(input logic [2:0] direction,input logic close_fork);
  reset=1;repeat(4)@(negedge clk);reset=0;card=direction;good=1;
  turn_line=0;centered=0;branch_geometry=0;branches=5;
  branch_geometry[31:30]=3;branch_geometry[25:24]=3;
  branch_geometry[40:32]=40;branch_geometry[48:41]=40;branch_geometry[57:49]=155;branch_geometry[65:58]=200;
  branch_geometry[74:66]=280;branch_geometry[82:75]=40;branch_geometry[91:83]=165;branch_geometry[99:92]=200;
  branch_geometry[108:100]=160;branch_geometry[116:109]=close_fork ? 180:80;
  repeat(6)frame();card=0;
  if(choice!=direction || visits!=1)$fatal(1,"colour did not commit");
 endtask
 task deadline;
  // Keep valid selected geometry until the total transaction budget expires.
  // This exercises the deadline path without first triggering a loss timeout.
  repeat(410)frame();
  if(state!=4 || !inhibit || left!=0 || right!=0 || choice==0)
   $fatal(1,"total deadline did not stop and retain ownership");
  branch_geometry[31:24]=0;branches=0;turn_line=1;centered=1;
 endtask
 initial begin
  start(4,1);deadline();repeat(4)frame();
  if(state==1 || !inhibit)$fatal(1,"four outgoing frames released deadline hold");
  frame();
  if(state!=1 || choice!=0)$fatal(1,"five stable outgoing frames cannot recover after total deadline");
  start(1,1);deadline();repeat(3)frame();good=0;frame();good=1;repeat(4)frame();
  if(state==1 || !inhibit)$fatal(1,"bad frame did not interrupt deadline recovery qualification");
  frame();if(state!=1 || choice!=0)$fatal(1,"left turn did not recover after fresh stable frames");
  start(4,0);deadline();repeat(12)frame();
  if(state!=4 || choice!=4 || !inhibit || left!=0 || right!=0)
   $fatal(1,"unturned approach used incoming stem to cancel selected colour");
  $display("PASS FINAL deadline stop, stable outgoing handoff, interrupted qualification and approach ownership");$finish;
 end
 initial begin #1000000;$fatal(1,"watchdog");end
endmodule
