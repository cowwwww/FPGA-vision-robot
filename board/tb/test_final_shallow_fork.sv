`timescale 1ns/1ps
module test_final_shallow_fork;
 logic clk=0;always #5 clk=~clk;
 logic reset=1,pixel_valid=0,sof=0,eof=0;
 logic [8:0] x=0;logic [7:0] y=0,gray=30;
 wire result_valid,good,red_target,junction_near;wire [2:0] branches;wire [127:0] branch_geometry;
 mission_vision #(.BRANCH_GEOMETRY(1)) dut(.clk,.reset,.pixel_valid,.sof,.eof,.frame_abort(1'b0),.geometry_reset(1'b0),.gray,.rgb565(16'd0),.x,.y,.thresholds(24'h969696),.result_valid,.good,.red_target,.junction_near,.branches,.branch_geometry);
 function automatic logic white(input integer xx,yy,mode);
  integer l,r,w,px;
  begin
   px=mode==2 ? 319-xx:xx;white=0;
   if(mode==1 || mode==2)begin l=128+(yy-144);r=170+3*(yy-144)/4;w=20;end
   else begin l=148+(yy-144)/8;r=172-(yy-144)/8;w=12;end
   if(mode==4)white=px>=150 && px<170;
   else if(yy<=152)white=(px>=l-w/2 && px<l+w/2)||(px>=r-w/2 && px<r+w/2);
   else if(yy<168)begin
    if(mode!=3)white=(mode==1 || mode==2) ? (px>=124 && px<188):(px>=141 && px<179);
   end else white=(mode==1 || mode==2) ? (px>=152 && px<176):(px>=150 && px<170);
  end
 endfunction
 task frame(input integer mode);
  for(integer k=0;k<76800;k=k+1)begin
   @(negedge clk);x=9'(k%320);y=8'(k/320);sof=k==0;eof=k==76799;pixel_valid=1;
   gray=white(k%320,k/320,mode) ? 8'd240:8'd30;
  end
  @(negedge clk);pixel_valid=0;sof=0;eof=0;
  if(!good || !result_valid)$fatal(1,"bad fixture frame");
  repeat(5)@(negedge clk);
 endtask
 task scenario(input integer mode,input logic fork_expected);
  reset=1;repeat(4)@(negedge clk);reset=0;frame(mode);frame(mode);
  $display("FORK mode=%0d branches=%b proof=%b validLR=%b merge=%0d",mode,branches,branch_geometry[31],branch_geometry[25:24],branch_geometry[116:109]);
  if(fork_expected && ((branches&5)!=5 || !branch_geometry[31] || branch_geometry[25:24]!=3))$fatal(1,"connected shallow fork not identified mode=%0d",mode);
  if(!fork_expected && branch_geometry[31])$fatal(1,"disconnected/single line falsely identified fork mode=%0d",mode);
 endtask
 initial begin
  if($test$plusargs("BOTH_RIGHT_ONLY"))scenario(1,1);
  else begin scenario(0,1);scenario(1,1);scenario(2,1);scenario(3,0);scenario(4,0);end
  $display("PASS FINAL shallow fork, both-right/both-left arms, disconnected and single-line negatives");$finish;
 end
 initial begin #30000000;$fatal(1,"watchdog");end
endmodule
