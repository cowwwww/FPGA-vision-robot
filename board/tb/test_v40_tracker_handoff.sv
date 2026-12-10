`timescale 1ns/1ps
// Real tracker publication feeds the real controller. Only row intervals are
// stimulated; geometry/tracked/valid bits are never forced or fabricated.
module test_v40_tracker_handoff;
 logic clk=0;always #5 clk=~clk;
 logic reset=1,start=0,proof=0,frame_event=0;
 logic [251:0] lo0=0,hi0=0,len0=0,lo1=0,hi1=0,len1=0;
 logic [33:0] seed_left,seed_right;
 logic [8:0] stem_x=160;
 logic [7:0] merge_y=180;
 logic [8:0] mid_lo=0,mid_hi=0,mid_len=0,mid_second=0,near_lo=0,near_hi=0,near_len=0,near_second=0;
 wire [127:0] geometry;
 logic [2:0] card=4;
 wire [2:0] branches=proof ? 3'b101:3'b000;
 wire mid_valid=mid_len>=8 && mid_len<=110 && mid_second<8;
 wire near_valid=near_len>=8 && near_len<=110 && near_second<8;
 wire [8:0] mc=9'((int'(mid_lo)+int'(mid_hi))/2),nc=9'((int'(near_lo)+int'(near_hi))/2);
 wire turn_line=mid_valid && near_valid;
 wire centered=turn_line && mc>=120 && mc<=200 && nc>=120 && nc<=200 &&
  int'(mc)-int'(nc)>=-30 && int'(mc)-int'(nc)<=30;
 wire signed [15:0] follow_left=turn_line ? 16'sd80:16'sd56,follow_right=follow_left;
 wire signed [15:0] left,right;wire inhibit;wire [3:0] state;wire [2:0] choice;wire [7:0] visits;
 branch_arm_tracker tracker(.clk,.reset,.abort_frame(1'b0),.start,.lo0,.hi0,.len0,.lo1,.hi1,.len1,
 .proof,.seed_left,.seed_right,.stem_x,.merge_y,.mid_lo,.mid_hi,.mid_len,.mid_second,.near_lo,.near_hi,.near_len,.near_second,.geometry);
 card_maze #(.CLKS_PER_MS(16),.GUIDED_BRANCH(1)) game(.clk,.reset,.enable(1'b1),.stopped(1'b0),.fault(1'b0),.frame_event,.good(1'b1),.red(1'b0),.near_bar(1'b0),.centered,
 .turn_line,.turn_position(mc),.turn_error(16'sd0),.branches,.card,.branch_geometry(geometry),.follow_left,.follow_right,.left,.right,.inhibit,.state,.choice,.visits);
 task scene(input integer mode);
  integer yy,l,r;
  begin
   lo0=0;hi0=0;len0=0;lo1=0;hi1=0;len1=0;proof=mode==0;
   mid_lo=0;mid_hi=0;mid_len=0;mid_second=0;near_lo=0;near_hi=0;near_len=0;near_second=0;
   for(integer i=0;i<28;i=i+1)begin
    yy=8+8*i;l=160-(224-yy)/2;r=160+(224-yy)/2;
    if(mode==0)begin
     lo0[9*i+:9]=9'(l-6);hi0[9*i+:9]=9'(l+5);len0[9*i+:9]=12;
     lo1[9*i+:9]=9'(r-6);hi1[9*i+:9]=9'(r+5);len1[9*i+:9]=12;
    end else if(mode==2 || mode==3)begin
     l=mode==2 ? 150:220;lo0[9*i+:9]=9'(l);hi0[9*i+:9]=9'(l+19);len0[9*i+:9]=20;
    end
   end
   if(mode==0)begin mid_lo=102;mid_hi=113;mid_len=12;mid_second=12;near_lo=132;near_hi=143;near_len=12;near_second=12;end
   if(mode==2 || mode==3)begin
    mid_lo=mode==2 ? 150:220;mid_hi=mid_lo+19;mid_len=20;
    near_lo=mid_lo;near_hi=mid_hi;near_len=20;
   end
  end
 endtask
 task frame;
  repeat(6)@(negedge clk);start=1;@(negedge clk);start=0;
  wait(tracker.busy);wait(!tracker.busy);
  @(negedge clk);frame_event=1;@(negedge clk);frame_event=0;repeat(31)@(negedge clk);
 endtask
 task begin_run(input logic [2:0] direction,input logic approach);
  reset=1;repeat(4)@(negedge clk);reset=0;card=direction;merge_y=approach ? 80:180;
  seed_left={8'd152,9'd124,8'd144,9'd120};seed_right={8'd152,9'd196,8'd144,9'd200};
  scene(0);repeat(6)frame();card=0;
  if(choice!=direction || state!=(approach ? 2:3))$fatal(1,"actual fork tracker failed to commit direction=%0d state=%0d geometry=%h",direction,state,geometry);
  scene(1);repeat(7)frame();
  $display("FORGOTTEN choice=%0d state=%0d tracked=%b seed=%b valid=%b gap=%0d",choice,state,tracker.tracked,geometry[30],geometry[25:24],game.guide_gap_ms);
  if(tracker.tracked!=0 || geometry[30] || geometry[25:24]!=0)$fatal(1,"actual tracker did not forget seven blank frames");
  if(choice!=direction || state!=(approach ? 2:3))$fatal(1,"transaction lost with tracker identity");
  if(game.guide_gap_ms<250)$fatal(1,"fixture has not reached recovery gap");
 endtask
 task outgoing(input logic [2:0] direction);
  begin_run(direction,0);scene(2);
  repeat(2)frame();if(state!=3)$fatal(1,"two ordinary-line frames handed off early");
  scene(1);frame();if(turn_line || state!=3)$fatal(1,"blank frame handed off");
  scene(2);repeat(4)frame();if(state!=3)$fatal(1,"less than five consecutive aligned frames handed off");
  frame();
  if(state!=1 || choice!=0 || inhibit || left!=80 || right!=80)$fatal(1,"forgotten actual tracker cannot hand back to ordinary line state%0d choice%0d",state,choice);
  if(tracker.tracked!=0 || geometry[25:24]!=0)$fatal(1,"fixture unexpectedly re-seeded forgotten arm");
 endtask
 initial begin
  outgoing(4);outgoing(1);
  begin_run(4,0);scene(3);repeat(5)frame();
  if(state!=1 || choice!=0 || centered)$fatal(1,"off-centre actual tracker cannot hand back");
  begin_run(4,1);scene(2);repeat(8)frame();
  if(state!=2 || choice!=4)$fatal(1,"incoming centred line cancelled APPROACH");
  $display("PASS V40 actual tracker seven-frame forgetting, five-frame aligned handoff, off-centre reset, TURN-only guard");$finish;
 end
 initial begin #2000000;$fatal(1,"watchdog");end
endmodule
