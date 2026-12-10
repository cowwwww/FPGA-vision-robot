`timescale 1ns/1ps
module test_stop_latency_transport;
 logic clk=0;always #10 clk=~clk;
 logic reset=1,stop_request=0,release_event=0,clear=0;
 logic [1:0] source=1;
 wire stopped,tx,busy,packet_done,packet_zero;
 wire signed [15:0] sent_left_mmps,sent_right_mmps;
 wire pending,valid,timed_out,armed;
 wire [31:0] last_cycles,worst_cycles,elapsed_cycles;
 wire [7:0] samples;wire [1:0] last_source;
 localparam CPB=434;
 safety_stop latch_stop(.clk,.reset,.stop_event(stop_request),.release_event,.stopped);
 // Same hardware timing and PWM configuration as robot_board firmware46.
 chassis_json_tx #(.MAX_MMPS(200),.MIN_RUN_PWM(56),.LINEAR_FROM_MIN(1),.START_PWM(75),.START_PACKETS(6),.REARM_PACKETS(5),.MAX_PWM(90),.MIN_TURN_PWM(85),.PERIOD_CLKS(1000000)) transport(
  .clk,.reset,.inhibit(stopped),.left(16'sd80),.right(16'sd80),.tx,.busy,.packet_done,.packet_zero,.sent_left_mmps,.sent_right_mmps);
 stop_latency_meter meter(.clk,.reset,.clear,.running(!stopped && !packet_zero),.stop_request,.source,
  .packet_done,.packet_zero,.pending,.valid,.timed_out,.armed,.last_cycles,.worst_cycles,.elapsed_cycles,.samples,.last_source);
 longint cycle=0,trigger_cycle=0,wire_zero_cycle=0;
 string line="";integer zeros=0;logic [7:0] rx;
 always @(posedge clk)cycle=cycle+1;
 // Independently decode the physical TX bits, including each complete stop bit.
 initial forever begin
  @(negedge tx);
  repeat(CPB/2)@(negedge clk);
  if(tx!==0)$fatal(1,"UART start bit");
  for(integer bitno=0;bitno<8;bitno++)begin repeat(CPB)@(negedge clk);rx[bitno]=tx;end
  repeat(CPB)@(negedge clk);if(tx!==1)$fatal(1,"UART stop bit");
  repeat(CPB/2)@(negedge clk);
  if(rx==10)begin
   if(line=="{\"T\":11,\"L\":0,\"R\":0}")begin zeros=zeros+1;wire_zero_cycle=cycle;end
   line="";
  end else line={line,rx};
 end
 initial begin
  integer before_count,old_zeros;longint expected,actual,maximum=0;
  repeat(5)@(negedge clk);reset=0;
  // Different packet phases; both decoded event sources use identical stop path.
  for(integer trial=0;trial<12;trial++)begin
   @(negedge clk);release_event=1;@(negedge clk);release_event=0;
   wait(packet_done && !packet_zero);repeat(3)@(negedge clk);
   // Alternate idle, next in-flight packet, and near packet end.
   if(trial%3!=0)begin wait(!busy);wait(busy);repeat((trial%3==1 ? 1:16)*10*CPB)@(negedge clk);end
   before_count=samples;old_zeros=zeros;source=trial%2==0 ? 1:2;stop_request=1;
   @(posedge clk);#1;trigger_cycle=cycle;
   wait(samples==before_count+1);@(negedge clk);
   expected=cycle-trigger_cycle-1;actual=last_cycles;
   if(actual<expected-1 || actual>expected+1)$fatal(1,"counter differs from testbench timestamp");
   if(zeros<=old_zeros)$fatal(1,"packet_done without complete physical zero JSON");
   if(actual+trigger_cycle<wire_zero_cycle || actual+trigger_cycle>wire_zero_cycle+3)
    $fatal(1,"completion is not aligned with physical newline stop bit: meter=%0d wire=%0d",actual+trigger_cycle,wire_zero_cycle);
   if(!stopped || !packet_zero || sent_left_mmps || sent_right_mmps)$fatal(1,"stop did not latch zeros");
   if(timed_out || last_source!=source || actual>2500000)$fatal(1,"latency/source/timeout failure");
   if(actual>maximum)maximum=actual;
   $display("LATENCY trial=%0d source=%0d cycles=%0d milliseconds=%0.6f",trial+1,source,actual,actual/50000.0);
   stop_request=0;repeat(3)@(negedge clk);
  end
  if(samples!=12 || worst_cycles!=maximum)$fatal(1,"worst/sample accounting");
  $display("PASS real UART stop latency: 12 phases/sources, full zero packet decoded, latch and worst-case accounting");$finish;
 end
 initial begin #1000000000;$fatal(1,"watchdog");end
endmodule
