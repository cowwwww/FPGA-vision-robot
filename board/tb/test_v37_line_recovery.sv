`timescale 1ns/1ps
module test_v37_line_recovery;
 logic clk=0;always #5 clk=~clk;
 logic reset=1,enable=1,stopped=0,fault=0,frame_event=0,good=1,red=0,near_bar=0,centered=0;
 logic turn_line=0;logic [8:0] turn_position=160;logic signed [15:0] turn_error=0;
 logic [2:0] branches=5,card=4;logic [127:0] branch_geometry=0;
 logic signed [15:0] follow_left=80,follow_right=80;
 wire signed [15:0] left,right;wire inhibit;wire [3:0] state;wire [2:0] choice;wire [7:0] visits;
 card_maze #(.CLKS_PER_MS(4),.GUIDED_BRANCH(1)) dut(.*);
 task frame;
  @(negedge clk);branch_geometry[15:0]=branch_geometry[15:0]+1;
  frame_event=1;@(negedge clk);frame_event=0;repeat(79)@(negedge clk);
 endtask
 task begin_right;
  reset=1;repeat(4)@(negedge clk);reset=0;
  card=4;branches=5;branch_geometry=0;
  branch_geometry[31:30]=3;branch_geometry[25]=1;
  branch_geometry[74:66]=280;branch_geometry[82:75]=40;
  branch_geometry[91:83]=165;branch_geometry[99:92]=200;
  branch_geometry[108:100]=160;branch_geometry[116:109]=80;
  repeat(5)frame();card=0;
  if(state!=2) $fatal(1,"right instruction did not commit");
 endtask
 initial begin
  begin_right();
  // Recorded V36 run: connected fork epoch changes as the fitted far
  // endpoint extends, while the selected direction and near stem stay put.
  branch_geometry[74:66]=183;branch_geometry[82:75]=64;
  branch_geometry[91:83]=151;branch_geometry[99:92]=96;frame();
  branch_geometry[23:16]=1;branch_geometry[74:66]=293;branch_geometry[82:75]=56;
  branch_geometry[91:83]=152;branch_geometry[99:92]=104;frame();
  if(state!=2 || inhibit) $fatal(1,"fresh connected fork re-seed falsely brakes approach");
  // Right label is lost but ordinary line following still has valid commands.
  branch_geometry[25]=0;branches=0;
  repeat(20)frame();
  if(state!=1 || inhibit || left!=80 || right!=80 || choice!=0)
   $fatal(1,"visible ordinary line must recover from lost selected arm");
  begin_right();follow_left=0;follow_right=0;branch_geometry[25]=0;branches=0;
  repeat(20)frame();
  if(state!=4 || !inhibit || left!=0 || right!=0)
   $fatal(1,"no line must wait safely in recover, not latch FAIL");
  // A usable line reappears. No KEY2/reset is needed.
  follow_left=60;follow_right=80;frame();frame();
  if(state!=1 || inhibit || left!=60 || right!=80) $fatal(1,"line return did not resume");
  fault=1;repeat(3)@(negedge clk);
  if(state!=6 || !inhibit) $fatal(1,"hard fault lost priority");
  $display("PASS V37 visible-line fallback, no-line hold, automatic resume, hard stop");$finish;
 end
endmodule
