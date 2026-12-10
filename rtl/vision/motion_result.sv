// Keep a diagnostic sum of accepted image shifts. These totals are not mm.
// Reject weak matches, search-edge matches and non-consecutive frame pairs.
// A lost frame or rejected match makes continuity_lost stay high until reset.
// Totals then contain only accepted shifts, not the motion during the gaps.
module motion_result #(
 parameter integer DW=5,TOTAL_WIDTH=32,TIMEOUT_CYCLES=5000000
)(
 input logic clk,reset,result_valid,match_valid,at_search_boundary,frame_dropped,
 input logic signed [DW-1:0] dx,dy,
 input logic [15:0] reference_id,current_id,
 output logic accepted,rejected,tracking_valid,continuity_lost,overflow,
 output logic signed [TOTAL_WIDTH-1:0] total_x,total_y
);
 localparam integer AW=$clog2(TIMEOUT_CYCLES+1);
 localparam logic signed [TOTAL_WIDTH:0] LIMIT_HIGH={2'b00,{(TOTAL_WIDTH-1){1'b1}}};
 localparam logic signed [TOTAL_WIDTH:0] LIMIT_LOW={2'b11,{(TOTAL_WIDTH-1){1'b0}}};
 logic [AW-1:0] age;
 logic seen_result;
 logic [15:0] last_id;
 logic signed [TOTAL_WIDTH:0] sum_x,sum_y;
 wire consecutive=current_id==16'(reference_id+16'd1);
 wire usable=match_valid && !at_search_boundary && consecutive;
 always_comb begin
  sum_x=(TOTAL_WIDTH+1)'(total_x)+(TOTAL_WIDTH+1)'(dx);
  sum_y=(TOTAL_WIDTH+1)'(total_y)+(TOTAL_WIDTH+1)'(dy);
 end
 initial begin
  if(TOTAL_WIDTH<DW || TIMEOUT_CYCLES<2) $fatal(1,"invalid motion_result parameters");
 end
 always_ff @(posedge clk) begin
  accepted<=0;rejected<=0;
  if(reset) begin
   total_x<=0;total_y<=0;overflow<=0;continuity_lost<=0;
   tracking_valid<=0;age<=0;seen_result<=0;last_id<=0;
  end else begin
   if(age<AW'(TIMEOUT_CYCLES)) age<=age+1'b1;
   if(age>=AW'(TIMEOUT_CYCLES-1)) begin
    tracking_valid<=0;continuity_lost<=1;
   end
   if(result_valid) begin
    seen_result<=1;last_id<=current_id;
    if(seen_result && reference_id!=last_id) continuity_lost<=1;
    if(usable) begin
     accepted<=1;age<=0;tracking_valid<=1;
     total_x<=sum_x>LIMIT_HIGH ? TOTAL_WIDTH'(LIMIT_HIGH):
              sum_x<LIMIT_LOW ? TOTAL_WIDTH'(LIMIT_LOW):TOTAL_WIDTH'(sum_x);
     total_y<=sum_y>LIMIT_HIGH ? TOTAL_WIDTH'(LIMIT_HIGH):
              sum_y<LIMIT_LOW ? TOTAL_WIDTH'(LIMIT_LOW):TOTAL_WIDTH'(sum_y);
     if(sum_x>LIMIT_HIGH || sum_x<LIMIT_LOW || sum_y>LIMIT_HIGH || sum_y<LIMIT_LOW) begin
      overflow<=1;continuity_lost<=1;
     end
    end else begin
     rejected<=1;tracking_valid<=0;continuity_lost<=1;
    end
   end
   // A capture fault wins over a result arriving on the same clock.
   if(frame_dropped) begin tracking_valid<=0;continuity_lost<=1;end
  end
 end
endmodule

// Read-only calibration evidence. Gross accepted Y shift is pixels, not mm
// and not a calibrated path length (yaw and stationary jitter can contribute).
module motion_quality_stats #(parameter integer DW=6)(
 input logic clk,reset,enable,result_valid,match_valid,at_search_boundary,
 input logic signed [DW-1:0] dy,
 input logic [15:0] reference_id,current_id,
 output logic [31:0] accepted_results,rejected_results,absolute_y_pixels
);
 wire usable=match_valid && !at_search_boundary && current_id==16'(reference_id+16'd1);
 wire [DW-1:0] magnitude=dy<0 ? $unsigned(-dy):$unsigned(dy);
 wire [32:0] next_total={1'b0,absolute_y_pixels}+33'(magnitude);
 always_ff @(posedge clk)begin
  if(reset)begin accepted_results<=0;rejected_results<=0;absolute_y_pixels<=0;end
  else if(enable && result_valid)begin
   if(usable)begin
    if(!(&accepted_results))accepted_results<=accepted_results+1'b1;
    absolute_y_pixels<=next_total[32] ? 32'hffffffff:next_total[31:0];
   end else if(!(&rejected_results))rejected_results<=rejected_results+1'b1;
  end
 end
endmodule

// Manual image-displacement acquisition window. Reset the matcher reference
// on each new run so no pair can span the paused interval. Units remain pixels.
module motion_measurement #(parameter integer DW=5)(
 input logic clk,reset,enable,clear,result_valid,match_valid,at_search_boundary,frame_dropped,
 input logic signed [DW-1:0] dx,dy,
 input logic [15:0] reference_id,current_id,
 output wire capture_reset,accepted,rejected,tracking_valid,continuity_lost,overflow,
 output wire signed [31:0] total_x,total_y
);
 logic previous_enable;
 always_ff @(posedge clk)if(reset)previous_enable<=0;else previous_enable<=enable;
 assign capture_reset=reset || clear || (enable && !previous_enable);
 motion_result #(.DW(DW)) accumulator(.clk,.reset(capture_reset),.result_valid(result_valid && enable),
  .match_valid,.at_search_boundary,.frame_dropped(frame_dropped && enable),.dx,.dy,.reference_id,.current_id,
  .accepted,.rejected,.tracking_valid,.continuity_lost,.overflow,.total_x,.total_y);
endmodule
