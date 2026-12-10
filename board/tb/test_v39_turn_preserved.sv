`timescale 1ns/1ps
module test_v39_turn_preserved;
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
 task geometry_case(input logic [2:0] direction,input logic square);
  start(direction,1);branch_geometry[48:41]=square ? 176:80;branch_geometry[82:75]=square ? 176:80;
  branch_geometry[40:32]=40;branch_geometry[74:66]=280;
  positive_pivots=0;negative_pivots=0;
  repeat(35)begin
   frame();
   if(direction==4 && left>right)positive_pivots++;
   if(direction==1 && left<right)negative_pivots++;
   if(square && direction==4 && left>0 && right<0)negative_pivots++;
   if(square && direction==1 && left<0 && right>0)positive_pivots++;
  end
  if(direction==4 && positive_pivots==0 || direction==1 && negative_pivots==0)
   $fatal(1,"v39 selected turn has no steering");
  if(square && (positive_pivots==0 || negative_pivots==0))$fatal(1,"right-angle selected turn has no pivot pulse");
  // Unique outgoing label remains offset; aligned bits intentionally remain0.
  branch_geometry[31]=0;branch_geometry[29:26]=direction==4 ? 4'b0010:4'b0001;
  branch_geometry[40:32]=100;branch_geometry[57:49]=100;
  branch_geometry[74:66]=220;branch_geometry[91:83]=220;
  branch_geometry[48:41]=80;branch_geometry[82:75]=80;
  centered=0;turn_line=1;repeat(35)frame();
  if(state!=1 || choice!=0)$fatal(1,"unique non-centred outgoing label could not hand off");
 endtask
 initial begin
  geometry_case(1,1);geometry_case(4,1);geometry_case(1,0);geometry_case(4,0);
  $display("PASS v39 left/right right-angle and obtuse steering, off-centre labelled handoff");$finish;
 end
 initial begin #1000000;$fatal(1,"watchdog");end
endmodule
