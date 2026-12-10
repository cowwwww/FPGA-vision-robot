`timescale 1ns/1ps
module test_stop_latency_display;
 logic clk=0;always #10 clk=~clk;
 logic reset=1;logic [31:0] cycles=0;wire [23:0] bcd;
 stop_latency_display dut(.*);
 task check(input logic [31:0] n,input logic [23:0] expected);
  cycles=n;repeat(160)@(negedge clk);
  if(bcd!==expected)$fatal(1,"display cycles=%0d bcd=%h expected=%h",n,bcd,expected);
 endtask
 initial begin
  repeat(3)@(negedge clk);reset=0;
  check(0,24'h000000);check(1,24'h000001);check(49,24'h000001);check(50,24'h000001);check(51,24'h000002);
  check(175000,24'h003500);check(1500000,24'h030000);check(2500000,24'h050000);
  check(10000000,24'h200000);check(32'hffffffff,24'h999999);
  $display("PASS stop latency display: ceiling microseconds, 3.500/30/50 ms and saturation");$finish;
 end
endmodule
