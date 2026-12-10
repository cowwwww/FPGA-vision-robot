// Command-based travel ESTIMATE, not encoder/visual odometry.
// Integrates the latest fully transmitted wheel speeds. A stalled chassis will
// still accumulate distance. Forward and reverse both add path length; an
// in-place turn adds zero. Reset/KEY3 clears the six decimal centimetre digits.
module command_distance #(
 parameter integer CLKS_PER_MS=50000
)(
 input logic clk,reset,clear,
 input logic signed [15:0] left_mmps,right_mmps,
 output logic [23:0] centimetres_bcd,
 output logic saturated
);
 localparam integer TW=$clog2(CLKS_PER_MS+1);
 logic [TW-1:0] timer;
 logic [14:0] fraction;
 integer sum_speed,magnitude,next_fraction;
 function automatic [23:0] increment_bcd(input [23:0] value);
  logic carry;
  begin
   increment_bcd=value;carry=1;
   for(integer i=0;i<6;i=i+1)begin
    if(carry)begin
     if(value[i*4+:4]==9)increment_bcd[i*4+:4]=0;
     else begin increment_bcd[i*4+:4]=value[i*4+:4]+1'b1;carry=0;end
    end
   end
  end
 endfunction
 always_comb begin
  sum_speed=int'(left_mmps)+int'(right_mmps);
  magnitude=sum_speed<0 ? -sum_speed:sum_speed;
  // Transport's per-wheel cap is at most 500 mm/s.
  if(magnitude>1000)magnitude=1000;
  // (L+R)/2 mm/s * 1 ms: 20,000 units per centimetre.
  next_fraction=int'(fraction)+magnitude;
 end
 always_ff @(posedge clk)begin
  if(reset || clear)begin timer<=0;fraction<=0;centimetres_bcd<=0;saturated<=0;end
  else if(timer==TW'(CLKS_PER_MS-1))begin
   timer<=0;
   if(!saturated)begin
    if(next_fraction>=20000)begin
     fraction<=15'(next_fraction-20000);
     if(centimetres_bcd==24'h999999)saturated<=1;
     else centimetres_bcd<=increment_bcd(centimetres_bcd);
    end else fraction<=15'(next_fraction);
   end
  end else timer<=timer+1'b1;
 end
endmodule
