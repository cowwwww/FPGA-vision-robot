module stop_latency_meter #(parameter integer TIMEOUT_CYCLES=10000000)(
 input logic clk,reset,clear,running,stop_request,packet_done,packet_zero,
 input logic [1:0] source,
 output logic pending,valid,timed_out,armed,
 output logic [31:0] last_cycles,worst_cycles,elapsed_cycles,
 output logic [7:0] samples,output logic [1:0] last_source
);
 // Observe only. The event and the existing transport completion pulse are
 // sampled on CLOCK_50. Nothing here feeds back to control or UART.
 logic [31:0] ticks,start_tick;
 logic previous_stop;
 wire [31:0] elapsed=ticks-start_tick;
 always_ff @(posedge clk)begin
  if(reset || clear)begin
   ticks<=0;start_tick<=0;previous_stop<=0;pending<=0;valid<=0;timed_out<=0;armed<=0;
   last_cycles<=0;worst_cycles<=0;elapsed_cycles<=0;samples<=0;last_source<=0;
  end else begin
   ticks<=ticks+1'b1;previous_stop<=stop_request;armed<=running;
   if(!pending && stop_request && !previous_stop && armed && !(packet_done && packet_zero))begin
    start_tick<=ticks;elapsed_cycles<=0;pending<=1;last_source<=source;
   end else if(pending)begin
    elapsed_cycles<=elapsed;
    if(packet_done && packet_zero)begin
     pending<=0;valid<=1;last_cycles<=elapsed;
     if(!valid || elapsed>worst_cycles)worst_cycles<=elapsed;
     if(samples!=255)samples<=samples+1'b1;
    end else if(elapsed>=32'(TIMEOUT_CYCLES))begin
     pending<=0;timed_out<=1;
    end
   end
  end
 end
endmodule

// Convert 50 MHz clock counts to ceiling microseconds, then six decimal digits.
// The display refresh is multi-cycle and cannot lengthen the stop datapath.
module stop_latency_display(input logic clk,reset,input logic [31:0] cycles,
 output logic [23:0] bcd);
 logic [1:0] state;
 logic start,done,busy,divide_by_zero;
 logic [31:0] numerator,quotient;
 logic [19:0] binary_us;
 logic [23:0] work_bcd,adjusted;
 logic [4:0] count;
 unsigned_divider #(.WIDTH(32)) div_us(.clk,.reset,.start,.numerator,.denominator(32'd50),
  .busy,.done,.divide_by_zero,.quotient);
 always_comb begin
  adjusted=work_bcd;
  for(integer i=0;i<6;i++)if(work_bcd[i*4+:4]>=5)adjusted[i*4+:4]=work_bcd[i*4+:4]+4'd3;
 end
 always_ff @(posedge clk)begin
  if(reset)begin state<=0;start<=0;numerator<=0;binary_us<=0;work_bcd<=0;count<=0;bcd<=0;end
  else case(state)
   0:begin numerator<=cycles>32'd49999950 ? 32'd49999950:cycles+32'd49;start<=1;state<=1;end
   1:begin start<=0;if(done)begin binary_us<=quotient[19:0];work_bcd<=0;count<=0;state<=2;end end
   2:begin
    work_bcd<={adjusted[22:0],binary_us[19]};binary_us<=binary_us<<1;
    if(count==19)state<=3;else count<=count+1'b1;
   end
   3:begin bcd<=work_bcd;state<=0;end
  endcase
 end
endmodule
