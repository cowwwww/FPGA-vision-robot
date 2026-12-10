// Run the teacher driver and our stop/display logic on the sonar clock.
module sonar_chain_top(
 input logic clk,reset,start_measure,echo,
 output wire trig,fresh,fault,blocked,sample,
 output wire [3:0] status,
 output wire [15:0] distance_bcd,
 output wire [11:0] distance
);
 wire valid=distance>0 && distance<=4000;
 sonar_range sensor(.clk,.rst(reset),.start_measure,.echo,.trig,.distance,.ready(),.valid(sample));
 // 300 ms at 43.904 MHz, equivalent to the board's 50 MHz timeout.
 distance_guard #(.TIMEOUT_CYCLES(13171200)) guard_u(
  .clk,.reset,.sample,.valid,.distance_mm({4'b0,distance}),.blocked,.fault);
 sonar_status #(.TIMEOUT_CYCLES(13171200)) display_u(
  .clk,.reset,.sample,.valid,.distance_mm({4'b0,distance}),.fresh,.status,.distance_bcd);
endmodule
