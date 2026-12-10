`timescale 1ns/1ps
// Regression from the live V35 loss: saved merge y136, selected left arm
// eventually shrinks to (5,200)-(10,224) and the current fork proof vanishes.
module test_v36_near_exit;
 logic clk=0;always #5 clk=~clk;
 logic reset=1,enable=1,stopped=0,fault=0,frame_event=0,good=1,red=0,near_bar=0,centered=0;
 logic turn_line=0;logic [8:0] turn_position=160;logic signed [15:0] turn_error=0;
 logic [2:0] branches=5,card=1;logic [127:0] branch_geometry=0;
 logic signed [15:0] follow_left=80,follow_right=80;
 wire signed [15:0] left,right;wire inhibit;wire [3:0] state;wire [2:0] choice;wire [7:0] visits;
 card_maze #(.CLKS_PER_MS(4),.GUIDED_BRANCH(1)) dut(.*);
 task frame;
  @(negedge clk);branch_geometry[15:0]=branch_geometry[15:0]+1;
  frame_event=1;@(negedge clk);frame_event=0;repeat(20)@(negedge clk);
 endtask
 initial begin
  branch_geometry[23:16]=3;branch_geometry[31:30]=3;branch_geometry[24]=1;
  branch_geometry[40:32]=40;branch_geometry[48:41]=40;
  branch_geometry[57:49]=155;branch_geometry[65:58]=224;
  branch_geometry[108:100]=160;branch_geometry[116:109]=136;
  repeat(4)@(negedge clk);reset=0;
  repeat(5)frame();card=0;
  if(state!=2) $fatal(1,"far fork must approach without early turning");
  // Near endpoint alone must not trigger: far part of arm is still distant.
  frame();if(state!=2) $fatal(1,"near endpoint alone authorized early turn");
  // Current split disappears as the camera reaches it; selected arm still
  // valid and entirely in the bottom portion. Do not drive past it waiting
  // for a merge-y value the detector can no longer publish.
  branch_geometry[31]=0;branches=0;
  branch_geometry[40:32]=5;branch_geometry[48:41]=200;
  branch_geometry[57:49]=10;branch_geometry[65:58]=224;
  frame();frame();
  if(state!=3) $fatal(1,"merge136 + bottom selected arm remains APPROACH until loss");
  if(left>=right) $fatal(1,"selected left arm must command left turn");
  // Loss of valid geometry never authorizes fresh motion.
  branch_geometry[24]=0;frame();
  if(!inhibit) $fatal(1,"invalid geometry must brake");
  $display("PASS V36 near-exit transition from live V35 evidence");$finish;
 end
endmodule
