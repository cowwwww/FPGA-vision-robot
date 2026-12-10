`timescale 1ns/1ps
module test_v39_bottom_stop;
 logic clk=0;always #5 clk=~clk;
 logic reset=1,pixel_valid=0,sof=0,eof=0,frame_abort=0;
 logic [8:0] x=0;logic [7:0] y=0;logic [15:0] rgb565=0;
 wire result_valid,good,red_target;
 mission_vision #(.TILED_STOP(1),.STOP_BOTTOM(1),.BRANCH_GEOMETRY(0)) dut(
 .clk,.reset,.pixel_valid,.sof,.eof,.frame_abort,.geometry_reset(1'b0),.gray(8'd50),.rgb565,.x,.y,.thresholds(24'hb4b4b4),.result_valid,.good,.red_target,.junction_near(),.branches(),.branch_geometry());
 task frame(input integer y0,y1,input logic [15:0] colour,input logic expected);
  for(integer k=0;k<76800;k=k+1)begin
   @(negedge clk);x=9'(k%320);y=8'(k/320);sof=k==0;eof=k==76799;pixel_valid=1;
   rgb565=(x>=80 && x<240 && y>=y0 && y<=y1) ? colour:16'd0;
  end
  @(negedge clk);pixel_valid=0;sof=0;eof=0;
  if(!result_valid || !good || red_target!=expected)$fatal(1,"bottom stop y%0d..%0d colour%h expected%0b got%0b good%0b valid%0b",y0,y1,colour,expected,red_target,good,result_valid);
  repeat(5)@(negedge clk);
 endtask
 initial begin
  repeat(4)@(negedge clk);reset=0;
  frame(60,90,16'hf800,0);frame(120,151,16'hf800,0);
  frame(208,239,16'hf800,1);
  frame(208,239,16'h001f,0);frame(208,239,16'h07e0,0);
  @(negedge clk);pixel_valid=1;sof=1;x=0;y=0;
  @(negedge clk);sof=0;frame_abort=1;
  @(negedge clk);pixel_valid=0;frame_abort=0;
  if(red_target || good)$fatal(1,"aborted frame must not report a valid stop");
  $display("PASS V39 bottom green stop: far/mid ignored, bottom accepted, directional colours and aborted frame rejected");$finish;
 end
 initial begin #20000000;$fatal(1,"watchdog");end
endmodule
