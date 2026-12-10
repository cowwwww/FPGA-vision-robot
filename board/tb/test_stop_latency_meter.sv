`timescale 1ns/1ps
module test_stop_latency_meter;
 logic clk=0;always #10 clk=~clk;
 logic reset=1,clear=0,running=0,stop_request=0,packet_done=0,packet_zero=0;
 logic [1:0] source=1;
 wire pending,valid,timed_out,armed;wire [31:0] last_cycles,worst_cycles,elapsed_cycles;
 wire [7:0] samples;wire [1:0] last_source;
 stop_latency_meter #(.TIMEOUT_CYCLES(100)) dut(.*);
 task trial(input integer duration,input logic [1:0] kind);
  running=1;repeat(3)@(negedge clk);source=kind;stop_request=1;
  @(negedge clk);running=0;
  repeat(duration-1)@(negedge clk);
  packet_done=1;packet_zero=1;
  @(negedge clk);packet_done=0;stop_request=0;
  if(!valid || pending || last_cycles!=duration || last_source!=kind)$fatal(1,"latency capture missing/wrong: cycles=%0d wanted=%0d",last_cycles,duration);
  repeat(3)@(negedge clk);
 endtask
 initial begin
  repeat(4)@(negedge clk);reset=0;
  trial(10,1);if(samples!=1 || worst_cycles!=10)$fatal(1,"first sample");
  trial(20,2);trial(5,1);if(samples!=3 || worst_cycles!=20)$fatal(1,"worst of three");
  // A stop while already idle must not fabricate a zero-latency result.
  stop_request=1;repeat(4)@(negedge clk);packet_done=1;packet_zero=1;
  @(negedge clk);packet_done=0;stop_request=0;if(samples!=3)$fatal(1,"idle stop counted");
  // Nonzero completions do not finish a trial; held/bouncing stop does not restart it.
  running=1;repeat(3)@(negedge clk);stop_request=1;
  @(negedge clk);running=0;stop_request=0;packet_done=1;packet_zero=0;
  @(negedge clk);packet_done=0;stop_request=1;repeat(3)@(negedge clk);
  packet_done=1;packet_zero=1;@(negedge clk);packet_done=0;stop_request=0;
  if(last_cycles!=5 || samples!=4)$fatal(1,"bounce/nonzero completion changed timing");
  running=1;repeat(3)@(negedge clk);stop_request=1;@(negedge clk);running=0;
  repeat(103)@(negedge clk);
  if(!timed_out || pending || samples!=4)$fatal(1,"timeout counted as pass");
  clear=1;@(negedge clk);clear=0;stop_request=0;
  if(valid || timed_out || samples || worst_cycles)$fatal(1,"clear did not clear results");
  $display("PASS stop latency meter: exact clocks, both sources, maximum, idle veto, bounce, nonzero packets, timeout and clear");$finish;
 end
endmodule
