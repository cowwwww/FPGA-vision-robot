`timescale 1ns/1ps
module test_v38_real_frame;
 logic clk=0;always #5 clk=~clk;
 logic reset=1,pixel_valid=0,sof=0,eof=0;
 logic [7:0] gray=0;
 logic [8:0] x=0;logic [7:0] y=0;
 wire feature_valid,frame_good;wire [2:0] row_valid,junction;
 wire [26:0] centroids,counts;
 byte unsigned pixels[0:76799];
 line_detector #(.ROBUST(1),.EDGE_CENTER(1)
`ifndef BASELINE
 ,.DOMINANT_RUN(1)
`endif
 ) dut(.clk,.reset,.pixel_valid,.sof,.eof,.frame_abort(1'b0),.gray,.threshold(8'd0),
 .dark_line(1'b0),.robust_en(1'b1),.x,.y,.feature_valid,.frame_good,.row_valid,.junction,.centroids,.counts);
 task frame(input integer synthetic);
  for(integer k=0;k<76800;k=k+1)begin
   @(negedge clk);x=9'(k%320);y=8'(k/320);sof=k==0;eof=k==76799;pixel_valid=1;
   gray=synthetic ? ((x>=70 && x<110)||(x>=210 && x<250) ? 8'd240:8'd50):pixels[k];
  end
  @(negedge clk);pixel_valid=0;sof=0;eof=0;
  wait(feature_valid);@(negedge clk);
 endtask
 initial begin
  $readmemh("real_frame.hex",pixels);
  repeat(4)@(negedge clk);reset=0;
  repeat(4)frame(0);
  $display("REAL rows=%b junction=%b centres=%0d/%0d/%0d counts=%0d/%0d/%0d",row_valid,junction,centroids[8:0],centroids[17:9],centroids[26:18],counts[8:0],counts[17:9],counts[26:18]);
  if(!frame_good || row_valid[2:1]!=2'b11 || junction[2])$fatal(1,"real main line lost to small near-row noise run");
  if(centroids[26:18]<70 || centroids[26:18]>110 || centroids[17:9]<70 || centroids[17:9]>115)$fatal(1,"real main line centre wrong");
  repeat(4)frame(1);
  if(junction!=3'b111 || row_valid!=0)$fatal(1,"equal-width branches must remain ambiguous rows=%b junction=%b",row_valid,junction);
  $display("PASS V38 real capture dominant line and equal-width branch rejection");$finish;
 end
 initial begin #20000000;$fatal(1,"watchdog");end
endmodule
