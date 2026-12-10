`timescale 1ns/1ps
module test_v37_motion_quality;
 logic clk=0;always #5 clk=~clk;
 logic reset=1,enable=1,result_valid=0,match_valid=1,at_search_boundary=0;
 logic signed [5:0] dy=0;logic [15:0] reference_id=0,current_id=1;
 wire [31:0] accepted_results,rejected_results,absolute_y_pixels;
 motion_quality_stats dut(.*);
 task sample(input integer shift,input logic valid_match,boundary);
  @(negedge clk);dy=6'(shift);match_valid=valid_match;at_search_boundary=boundary;
  result_valid=1;@(negedge clk);result_valid=0;@(negedge clk);
 endtask
 initial begin
  repeat(3)@(negedge clk);reset=0;
  sample(7,1,0);sample(-7,1,0);sample(9,0,0);sample(11,1,1);
  current_id=3;sample(5,1,0);current_id=1;enable=0;sample(8,1,0);
  if(accepted_results!=2 || rejected_results!=3 || absolute_y_pixels!=14)
   $fatal(1,"quality stats must count accepted magnitudes, reject gaps and freeze when disabled");
  reset=1;@(negedge clk);reset=0;
  if(accepted_results!=0 || rejected_results!=0 || absolute_y_pixels!=0) $fatal(1,"clear failed");
  $display("PASS V37 motion quality counters");$finish;
 end
endmodule
