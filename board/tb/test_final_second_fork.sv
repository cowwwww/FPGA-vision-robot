`timescale 1ns/1ps
// Public controller inputs reproduce two physical junctions with the same
// image-derived epoch. Clear-strip evidence arrives before the first handoff.
module test_final_second_fork;
 logic clk=0;always #5 clk=~clk;
 logic reset=1,enable=1,stopped=0,fault=0,frame_event=0,good=1,red=0,near_bar=0,centered=0;
 logic turn_line=0;logic [8:0] turn_position=160;logic signed [15:0] turn_error=0;
 logic [2:0] branches=0,card=0;logic [127:0] branch_geometry=0;
 logic signed [15:0] follow_left=80,follow_right=80;
 wire signed [15:0] left,right;wire inhibit;wire [3:0] state;wire [2:0] choice;wire [7:0] visits;
 card_maze #(.CLKS_PER_MS(4),.GUIDED_BRANCH(1)) dut(.*);
 task frame;
  @(negedge clk);branch_geometry[15:0]=branch_geometry[15:0]+1;frame_event=1;
  @(negedge clk);frame_event=0;repeat(79)@(negedge clk);
 endtask
 task duplicate_frame;
  @(negedge clk);frame_event=1;
  @(negedge clk);frame_event=0;repeat(79)@(negedge clk);
 endtask
 task fork_scene;
  branches=5;branch_geometry[31:30]=3;branch_geometry[29:26]=0;branch_geometry[25:24]=3;
  branch_geometry[40:32]=40;branch_geometry[48:41]=40;
  branch_geometry[57:49]=155;branch_geometry[65:58]=200;
  branch_geometry[74:66]=280;branch_geometry[82:75]=40;
  branch_geometry[91:83]=165;branch_geometry[99:92]=200;
  branch_geometry[108:100]=160;branch_geometry[116:109]=180;
  centered=0;turn_line=0;
 endtask
 task begin_run;
  reset=1;repeat(4)@(negedge clk);reset=0;
  branch_geometry=0;branch_geometry[23:16]=7;card=4;fork_scene();repeat(6)frame();
  if(state!=3 || choice!=4 || visits!=1)$fatal(1,"first right fork did not commit");
  repeat(16)frame();
  if(visits!=1 || choice!=4)$fatal(1,"held first strip/fork recommitted");
 endtask
 task outgoing_scene;
  branches=0;branch_geometry[31]=0;branch_geometry[25:24]=2;
  branch_geometry[27]=1;branch_geometry[29]=1;
  branch_geometry[74:66]=160;branch_geometry[82:75]=40;
  branch_geometry[91:83]=160;branch_geometry[99:92]=200;
  centered=1;turn_line=1;
 endtask
 task finish_first;
  integer frames;
  outgoing_scene();frames=0;
  while(state!=1 && frames<30)begin frame();frames=frames+1;end
  if(state!=1 || visits!=1 || choice!=0)$fatal(1,"first stable outgoing line did not complete");
 endtask
 task second_commit(input logic [2:0] next_card);
  card=next_card;fork_scene();repeat(6)frame();
  if(visits!=2 || choice!=next_card || (state!=2 && state!=3))
   $fatal(1,"second same-epoch fork ignored: state=%0d visits=%0d choice=%0d",state,visits,choice);
  repeat(10)frame();if(visits!=2)$fatal(1,"second strip recommitted while still visible");
 endtask
 task interrupted_clear(input logic duplicate);
  begin_run();finish_first();card=0;repeat(2)frame();
  if(duplicate)duplicate_frame();
  else begin good=0;frame();good=1;end
  // The interruption must discard both preceding clear observations. A
  // single subsequent clear frame cannot authorize a fresh instruction.
  frame();card=1;fork_scene();repeat(6)frame();
  if(visits!=1 || choice!=0 || state!=1)
   $fatal(1,"interrupted FOLLOW clearance rearmed early: duplicate=%0d",duplicate);
  outgoing_scene();card=0;repeat(3)frame();second_commit(1);
 endtask
 initial begin
  // No clear frame occurs after FOLLOW: the preceding TURN clear window must
  // rearm this transaction and must release the appearance-derived epoch.
  begin_run();card=0;finish_first();second_commit(1);
  // Distinct physical strips may carry the same colour and same geometry.
  begin_run();card=0;finish_first();second_commit(4);
  // A strip which never cleared is still consumed, even after a valid line
  // handoff and an appearance of another fork. Clearance is mandatory.
  begin_run();finish_first();fork_scene();repeat(12)frame();
  if(visits!=1 || choice!=0 || state!=1)$fatal(1,"uncleared strip recommitted after handoff");
  outgoing_scene();card=0;repeat(4)frame();second_commit(1);
  interrupted_clear(0);interrupted_clear(1);
  $display("PASS FINAL second fork: TURN clearance, same epoch/colour, held-card lockout, interrupted FOLLOW clearance");$finish;
 end
 initial begin #2000000;$fatal(1,"watchdog");end
endmodule
