// Approximate net image displacement, not wheel travel or 2-D visual odometry.
// Approximate calibration: floor(abs(pixel_total) * 194 / 100) millimetres.
// User requested half of firmware41: restore194/100 with unchanged datapath.
// Multi-cycle constant multiplication, restoring division and double dabble.
module image_distance_display(
 input logic clk,reset,
 input logic signed [31:0] image_total_y,
 output logic [23:0] millimetres_bcd,
 output logic negative,saturated,updated
);
 localparam logic [2:0] SAMPLE=0,MULTIPLY=1,DIVIDE=2,CLAMP=3,BCD=4,PUBLISH=5;
 localparam logic [7:0] SCALE_NUMERATOR=8'd194;
 logic [2:0] state;
 logic [5:0] count;
 logic sign_q,saturated_q;
 logic [39:0] addend,product,quotient;
 logic [7:0] remainder,remainder_shift;
 logic [19:0] binary_mm;
 logic [23:0] bcd_work,bcd_adjusted;
 always_comb begin
  remainder_shift={remainder[6:0],product[39]};
  bcd_adjusted=bcd_work;
  for(integer i=0;i<6;i=i+1)
   if(bcd_work[i*4+:4]>=5)bcd_adjusted[i*4+:4]=bcd_work[i*4+:4]+4'd3;
 end
 always_ff @(posedge clk)begin
  updated<=0;
  if(reset)begin
   state<=SAMPLE;count<=0;sign_q<=0;saturated_q<=0;
   addend<=0;product<=0;quotient<=0;remainder<=0;binary_mm<=0;bcd_work<=0;
   millimetres_bcd<=0;negative<=0;saturated<=0;updated<=0;
  end else case(state)
   SAMPLE:begin
    // Two's complement in unsigned 32 bits also represents abs(INT_MIN).
    addend<={8'd0,image_total_y[31] ? (~$unsigned(image_total_y)+32'd1):$unsigned(image_total_y)};
    sign_q<=image_total_y[31];product<=0;count<=0;state<=MULTIPLY;
   end
   MULTIPLY:begin
    if(SCALE_NUMERATOR[count[2:0]])product<=product+addend;
    addend<=addend<<1;
    if(count==7)begin count<=0;quotient<=0;remainder<=0;state<=DIVIDE;end
    else count<=count+1'b1;
   end
   DIVIDE:begin
    product<=product<<1;
    if(remainder_shift>=100)begin
     remainder<=remainder_shift-8'd100;quotient<={quotient[38:0],1'b1};
    end else begin remainder<=remainder_shift;quotient<={quotient[38:0],1'b0};end
    if(count==39)state<=CLAMP;else count<=count+1'b1;
   end
   CLAMP:begin
    saturated_q<=quotient>40'd999999;
    binary_mm<=quotient>40'd999999 ? 20'd999999:quotient[19:0];
    bcd_work<=0;count<=0;state<=BCD;
   end
   BCD:begin
    bcd_work<={bcd_adjusted[22:0],binary_mm[19]};binary_mm<=binary_mm<<1;
    if(count==19)state<=PUBLISH;else count<=count+1'b1;
   end
   PUBLISH:begin
    millimetres_bcd<=bcd_work;negative<=sign_q;saturated<=saturated_q;
    updated<=1;state<=SAMPLE;
   end
   default:state<=SAMPLE;
  endcase
 end
endmodule
