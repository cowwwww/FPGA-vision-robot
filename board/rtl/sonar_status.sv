// Show whether the latest sonar reading is still usable.
module sonar_status #(
 parameter integer TIMEOUT_CYCLES=15000000
)(
 input logic clk,reset,sample,valid,
 input logic [15:0] distance_mm,
 output logic fresh,
 output logic [3:0] status,
 output logic [15:0] distance_bcd
);
 localparam integer AW=$clog2(TIMEOUT_CYCLES+1);
 logic [AW-1:0] age;
 logic seen,invalid;
 logic [15:0] last_distance;
 integer value;
 always_ff @(posedge clk)begin
  if(reset)begin age<=AW'(TIMEOUT_CYCLES);seen<=0;invalid<=0;last_distance<=0;end
  else begin
   if(age<AW'(TIMEOUT_CYCLES))age<=age+1'b1;
   if(sample)begin
    seen<=1;invalid<=!valid;age<=0;last_distance<=distance_mm;
   end
  end
 end
 always_comb begin
  fresh=seen && !invalid && age<AW'(TIMEOUT_CYCLES);
  // 0: waiting, 1: fresh, 2: invalid, 3: timeout.
  status=!seen ? 4'd0:invalid ? 4'd2:fresh ? 4'd1:4'd3;
  value=fresh ? int'(last_distance):0;
  distance_bcd={4'(value/1000),4'((value/100)%10),4'((value/10)%10),4'(value%10)};
 end
endmodule
