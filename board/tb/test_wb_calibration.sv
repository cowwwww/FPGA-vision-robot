module test_wb_calibration;
 logic clk=0,reset=1,calibrate=1;
 always #5 clk=~clk;
 wire sioc,cam_reset_n,cam_pwdn,done,error;
 wire siod=1'b0; // mock sensor ACKs every SCCB transaction
 ov7670_config #(.SCCB_CLK_HZ(1000),.AUTO_WHITE_BALANCE(0)) dut(.*);
 integer cycles=0,last_tuning=-1,freezes=0,auto_enables=0;
 always @(posedge clk)begin
  cycles<=cycles+1;
  if(dut.valid && dut.ready)begin
   if(dut.cmd==16'h13e7)auto_enables<=auto_enables+1;
   if(dut.cmd==16'h7804)last_tuning<=cycles;
   if(dut.cmd==16'h13e5)begin
    assert(!calibrate) else $fatal(1,"freeze while calibration switch is on");
    assert(cycles-last_tuning>=3000) else $fatal(1,"insufficient white balance settle time");
    freezes<=freezes+1;
   end
  end
 end
 task automatic wait_done;
  for(int i=0;i<15000;i++)begin
   @(negedge clk);
   if(done)return;
  end
  $fatal(1,"configuration timeout");
 endtask
 initial begin
  repeat(3)@(negedge clk);reset=0;
  repeat(15000)@(negedge clk);
  assert(!done && freezes==0)else $fatal(1,"must hold learning until switch off");
  calibrate=0;wait_done();repeat(100)@(negedge clk);
  assert(freezes==1 && auto_enables==1)else $fatal(1,"first learn/freeze sequence");
  calibrate=1;repeat(15000)@(negedge clk);
  assert(!done && freezes==1)else $fatal(1,"recalibration must wait for release");
  calibrate=0;wait_done();repeat(100)@(negedge clk);
  assert(freezes==2 && auto_enables==2)else $fatal(1,"second learn/freeze sequence");
  $display("PASS SW4 white calibration: auto enable, >=3s settling, hold, freeze, repeated calibration");
  $finish;
 end
endmodule
