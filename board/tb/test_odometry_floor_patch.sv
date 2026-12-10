`timescale 1ns/1ps
`include "board_motion_config.svh"
module test_odometry_floor_patch;
 logic clk=0;always #5 clk=~clk;
 logic reset=1,pixel_valid=0,sof=0,eof=0;
 logic [8:0] x=0;logic [7:0] y=0,gray=0;
 wire result_valid,match_valid,at_search_boundary,frame_dropped;
 wire signed [5:0] dx,dy;
 wire [15:0] reference_id,current_id;
 wire accepted,rejected,tracking_valid,continuity_lost,overflow;
 wire signed [31:0] total_x,total_y;
 byte unsigned pixels[0:76799];
 integer seen=0,last_dx=0,last_dy=0;
 logic last_match,last_boundary;
 camera_motion #(`BOARD_MOTION_CONFIG) dut(.clk,.reset,.pixel_valid,.sof,.eof,
  .frame_abort(1'b0),.gray,.x,.y,.result_valid,.match_valid,.at_search_boundary,
  .dx,.dy,.reference_id,.current_id,.frame_dropped,
  .busy(),.dropped_frames(),.best_sad(),.second_sad(),.contrast());
 motion_result #(.DW(6)) sum(.clk,.reset,.result_valid,.match_valid,
  .at_search_boundary,.frame_dropped,.dx,.dy,.reference_id,.current_id,
  .accepted,.rejected,.tracking_valid,.continuity_lost,.overflow,.total_x,.total_y);
 always @(negedge clk)if(result_valid)begin
  seen=seen+1;last_dx=int'(dx);last_dy=int'(dy);
  last_match=match_valid;last_boundary=at_search_boundary;
 end
 task restart;
  reset=1;repeat(4)@(negedge clk);reset=0;seen=0;
 endtask
 // Recorded floor texture plus a 40px-wide featureless white tape down centre.
 // Translating this scene has a known answer independently of the SAD result.
 task frame(input integer sx,sy,input logic blank);
  integer xx,yy;
  for(integer k=0;k<76800;k=k+1)begin
   @(negedge clk);x=9'(k%320);y=8'(k/320);sof=k==0;eof=k==76799;pixel_valid=1;
   xx=(int'(x)-sx+320)%320;yy=(int'(y)-sy+240)%240;
   gray=blank ? 8'd200 : ((xx>=140 && xx<180) ? 8'd255:pixels[yy*320+xx]);
  end
  @(negedge clk);pixel_valid=0;sof=0;eof=0;
  repeat(400000)@(negedge clk);
 endtask
 task require_shift(input integer ex,ey,input string name);
  if(seen==0 || !last_match || last_boundary || last_dx!=ex || last_dy!=ey || total_x!=ex || total_y!=ey)
   $fatal(1,"%s: seen=%0d valid=%b edge=%b shift=%0d,%0d total=%0d,%0d",name,seen,last_match,last_boundary,last_dx,last_dy,total_x,total_y);
 endtask
 initial begin
  $readmemh("recorded_floor.hex",pixels);
  restart();frame(0,0,0);frame(0,4,0);
  require_shift(0,4,"forward travel beside central white tape must be measured");
  frame(0,4,0);
  if(!last_match || last_dx!=0 || last_dy!=0 || total_y!=4)$fatal(1,"stationary image must not add distance");
  restart();frame(0,0,0);frame(-3,-8,0);require_shift(-3,-8,"reverse and lateral texture motion");
  restart();frame(0,0,0);frame(0,11,0);
  if(!last_boundary || total_y!=0 || !continuity_lost)$fatal(1,"search-edge motion must remain rejected");
  restart();frame(0,0,1);frame(0,4,1);
  if(last_match || total_y!=0 || !continuity_lost)$fatal(1,"textureless floor must not invent distance");
  $display("PASS board odometry: centred white tape, known floor shifts, stationary, boundary and blank rejection");$finish;
 end
 initial begin #100000000;$fatal(1,"watchdog");end
endmodule
