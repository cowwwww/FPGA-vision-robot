`timescale 1ns/1ps
module test_fork45_capture;
 logic clk=0;always #5 clk=~clk;
 logic reset=1,pixel_valid=0,sof=0,eof=0;
 logic [8:0] x=0;logic [7:0] y=0,gray=0;
 wire result_valid,good,red_target,junction_near;wire [2:0] branches;wire [127:0] branch_geometry;
 logic [7:0] pixels[0:76799];
 mission_vision #(.BRANCH_GEOMETRY(1)) dut(.clk,.reset,.pixel_valid,.sof,.eof,.frame_abort(1'b0),.geometry_reset(1'b0),.gray,.rgb565(16'd0),.x,.y,.thresholds(24'ha1aebf),.result_valid,.good,.red_target,.junction_near,.branches,.branch_geometry);
 task frame(input integer mode);
  integer xx,yy,xxsrc,delta,l,r,w,centre,merge;logic white;
  for(integer k=0;k<76800;k++)begin
   @(negedge clk);xx=k%320;yy=k/320;x=9'(xx);y=8'(yy);sof=k==0;eof=k==76799;pixel_valid=1;
   if(mode<2)begin xxsrc=mode==1 ? 319-xx:xx;gray=pixels[yy*320+xxsrc];end
   else begin
    centre=mode==3 ? 110:mode==4 ? 205:160;merge=mode==5 ? 196:96;delta=merge-yy;w=mode==6 ? 40:24;
    l=centre-(mode==6 ? delta/3:delta);r=centre+(mode==6 ? delta/3:delta/2);
    white=yy<merge ? ((xx>=l-w/2 && xx<=l+w/2)||(xx>=r-w/2 && xx<=r+w/2)):(xx>=centre-w/2 && xx<=centre+w/2);
    if(mode==7)white=(xx>=80 && xx<=105)||(xx>=210 && xx<=235);
    if(mode==8)white=xx>=centre-w/2 && xx<=centre+w/2;
    if(mode==9)white=yy<80 ? ((xx>=80 && xx<=105)||(xx>=210 && xx<=235)):(xx>=148 && xx<=172);
    if(mode==10)white=yy<96 ? xx>=60+yy && xx<=84+yy:xx>=156 && xx<=180;
    if(mode==11)white=yy<96 ? ((xx>=80 && xx<=105)||(xx>=210 && xx<=235)):xx>=80 && xx<=235;
    gray=white ? (yy<64 ? 8'd210:8'd245):8'd35;
   end
  end
  @(negedge clk);pixel_valid=0;sof=0;eof=0;repeat(5)@(negedge clk);
 endtask
 task scenario(input integer mode,input logic expect_fork);
  reset=1;repeat(4)@(negedge clk);reset=0;repeat(3)frame(mode);
  $display("FORK45 mode=%0d branches=%b proof=%b validLR=%b merge=%0d",mode,branches,branch_geometry[31],branch_geometry[25:24],branch_geometry[116:109]);
  if(!good)$fatal(1,"incomplete frame");
  if(expect_fork && ((branches&5)!=5 || !branch_geometry[31] || branch_geometry[25:24]!=3))$fatal(1,"connected fork missed mode=%0d",mode);
  if(!expect_fork && branch_geometry[31])$fatal(1,"false fork mode=%0d",mode);
  if(mode==5 && !junction_near)$fatal(1,"near fork not reported");
 endtask
 initial begin
  $readmemh("fork45_real_frame.hex",pixels);
  for(integer mode=0;mode<12;mode++)scenario(mode,mode<7);
  $display("PASS FORK45 real capture, mirror, offsets, near/shallow forks and parallel/single/disconnected/L/U negatives");$finish;
 end
 initial begin #100000000;$fatal(1,"watchdog");end
endmodule
