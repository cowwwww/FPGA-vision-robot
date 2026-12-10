module test_v26_strip;
 logic clk=0,reset=1,pixel_valid=0,sof=0,eof=0,frame_abort=0,enable=1;
 logic [8:0] x=0;
 logic [7:0] y=0,gray=100;
 logic [3:0] label=0;
 wire [53:0] edges={{3{9'd163}},{3{9'd156}}};
 logic [2:0] valid_rows=3'b111;
 bit noise=0;
 wire [7:0] track_gray;
 box_line dut(.*);
 always #5 clk=~clk;
 task automatic frame(input int left,right);
  @(negedge clk);pixel_valid=1;sof=1;x=0;y=0;label=0;
  @(negedge clk);sof=0;y=120;
  for(int i=0;i<320;i++)begin x=9'(i);label=((i>=left && i<=right)||(noise && (i==20 || (i>=270 && i<=283))))?2:0;@(negedge clk);end
  x=319;y=239;eof=1;label=0;@(negedge clk);eof=0;pixel_valid=0;
  x=160;y=120;label=2;#1;
 endtask
 initial begin
  repeat(3)@(negedge clk);reset=0;
  frame(156,163);assert(track_gray==255)else $fatal(1,"8px tape-width colour must guide line");
  noise=1;frame(156,163);assert(track_gray==255)else $fatal(1,"remote noise cannot erase central guide");
  valid_rows=0;frame(156,163);assert(track_gray==255)else $fatal(1,"guide retains its tape anchor through covered rows");
  noise=0;frame(0,-1);assert(track_gray==0)else $fatal(1,"missing strip revokes guidance");
  frame(156,163);assert(track_gray==255)else $fatal(1,"brief dropout retains anchor");
  repeat(10)frame(0,-1);
  frame(156,163);assert(track_gray==0)else $fatal(1,"expired anchor cannot invent a line");
  valid_rows=7;frame(156,163);
  frame(20,27);assert(track_gray==0)else $fatal(1,"roadside strip must not invent line");
  frame(158,161);assert(track_gray==0)else $fatal(1,"tiny stripe remains rejected");
  frame(156,163);frame_abort=1;@(negedge clk);frame_abort=0;#1;
  assert(track_gray==0)else $fatal(1,"abort clears guide");
  $display("PASS V29 remote-speck immunity, bounded anchor recovery; 8px colour strip follows anchored tape; side strip/noise/abort rejected");$finish;
 end
endmodule
