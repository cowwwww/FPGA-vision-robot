`timescale 1ns/1ps
module test_final_junction;
 logic clk=0; always #5 clk=~clk;
 logic reset=1,enable=1,stopped=0,fault=0,frame_event=0,good=1,red=0,near_bar=0,centered=0;
 logic turn_line=0; logic [8:0] turn_position=160; logic signed [15:0] turn_error=0;
 logic [2:0] branches=0,card=0; logic [127:0] branch_geometry=0;
 logic signed [15:0] follow_left=80,follow_right=80;
 wire signed [15:0] left,right; wire inhibit; wire [3:0] state; wire [2:0] choice; wire [7:0] visits;
 card_maze #(.CLKS_PER_MS(4),.GUIDED_BRANCH(1)) dut(.*);
 task cycles(input integer n); repeat(n) @(negedge clk); endtask
 task frame;
  branch_geometry[15:0]=branch_geometry[15:0]+1;
  frame_event=1;cycles(1);frame_event=0;cycles(20);
 endtask
 task start;
  reset=1;cycles(3);reset=0;card=0;branches=0;branch_geometry=0;good=1;red=0;fault=0;near_bar=0;
  frame();frame();
 endtask
 task set_fork(input integer depth);
  branches=5;branch_geometry[31:30]=3;branch_geometry[25:24]=3;
  branch_geometry[40:32]=40;branch_geometry[48:41]=40;
  branch_geometry[57:49]=155;branch_geometry[65:58]=200;
  branch_geometry[74:66]=280;branch_geometry[82:75]=40;
  branch_geometry[91:83]=165;branch_geometry[99:92]=200;
  branch_geometry[108:100]=160;branch_geometry[116:109]=8'(depth);
 endtask
 initial begin
  start();set_fork(80);frame();frame();
  if(state!=1 || choice!=0) $fatal(1,"uncoloured fork must stay ordinary corner/follow");
  start();card=1;frame();frame();frame();frame();card=0;
  // Card leaves view before fork: 500ms travel must not erase the decision.
  repeat(25) begin cycles(60);frame();end
  set_fork(80);frame();
  if(state!=2 || choice!=1) $fatal(1,"pre-junction colour expired before fork");
  if(left!=right || left<=0) $fatal(1,"far fork starts turning using arm near endpoint");
  branch_geometry[23:16]=1;frame();
  if(inhibit) $fatal(1,"same geometry with new detector epoch must recover");
  // Missing one frame brakes, but must not latch FAIL.
  good=0;frame();if(!inhibit) $fatal(1,"bad frame did not brake");
  good=1;frame();cycles(900);frame();
  if(state==6) $fatal(1,"transient observation permanently latched FAIL");
  set_fork(180);near_bar=1;frame();frame();
  if(state!=3) $fatal(1,"near fork never enters turn");
  // A short loss of the selected arm brakes, and fresh proof can resume.
  branch_geometry[24]=0;
  repeat(5) begin frame();cycles(60);end
  if(state==6 || !inhibit) $fatal(1,"short geometry loss must hold without latching FAIL");
  branch_geometry[24]=1;repeat(12) begin frame();cycles(60);end
  if(state==6 || inhibit) $fatal(1,"selected geometry did not recover after loss");
  // The chosen arm becomes the single aligned outgoing line. After braking
  // and stationary confirmations, the transaction must actually complete.
  branch_geometry[31]=0;branches=0;
  branch_geometry[26]=1;branch_geometry[28]=1;
  branch_geometry[40:32]=160;branch_geometry[57:49]=160;
  repeat(15) begin frame();cycles(60);end
  if(state!=1 || visits!=1) $fatal(1,"stable outgoing line did not hand back to follow");
  red=1;cycles(2);if(!inhibit || state!=5) $fatal(1,"green stop lost priority");
  start();card=4;frame();frame();frame();frame();set_fork(80);frame();
  if(choice!=4 || state!=2) $fatal(1,"red must select right");
  branch_geometry[25]=0;
  repeat(65) begin frame();cycles(60);end
  if(state==1 || !inhibit || choice!=4) $fatal(1,"persistent label loss must retain colour and stop");
  repeat(15) begin frame();cycles(60);end
  if(state!=4 || !inhibit || choice!=4) $fatal(1,"loss budget did not enter stopped recovery");
  start();card=1;frame();frame();frame();frame();card=5;set_fork(80);frame();
  if(state!=1 || visits!=0) $fatal(1,"mixed colours must veto remembered instruction");
  start();card=1;frame();frame();frame();frame();card=0;
  repeat(130) begin cycles(60);frame();end
  set_fork(80);frame();if(state!=1) $fatal(1,"expired card leaked to later junction");
  start();fault=1;cycles(2);if(state!=6 || !inhibit) $fatal(1,"hard fault must stop");
  $display("PASS FINAL junction: no-colour, cached colour, far/near gate, epoch, dropout, stop, fault");$finish;
 end
 initial begin #1000000;$fatal(1,"watchdog");end
endmodule


