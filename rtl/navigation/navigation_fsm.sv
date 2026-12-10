// Stop when the line is lost. Resume after RECOVER_FRAMES usable frames in a row.
// Optional bounded dropout hold uses the last good steering (state 7).
// Malformed frames, sensors, stop events and stale input still stop immediately.
// bypass=1 selects basic line following instead of the curve-based target.
// Connect the physical SW0 switch to bypass in the board wrapper.
module navigation_fsm #(
 parameter integer FRAME_TIMEOUT=5000000,RECOVER_FRAMES=3,BASE_SPEED=96,
 parameter integer HOLD_FRAMES=0,HOLD_CYCLES=5000000
)(
 input logic clk,reset,stopped,stop_event,bypass,
 input logic feature_valid,frame_good,
 input logic [2:0] row_valid,
 input logic signed [15:0] basic_error,advanced_error,heading,
 input logic sensor_required,sensor_fault,obstacle,
 output logic inhibit,
 output logic signed [15:0] steering,
 output logic [7:0] speed,
 output logic [3:0] state
);
 localparam integer AW=$clog2(FRAME_TIMEOUT+1),RW=$clog2(RECOVER_FRAMES+1);
 logic [AW-1:0] age;
 logic [RW-1:0] good_frames;
 localparam integer LW=$clog2(HOLD_FRAMES+2),HW=$clog2(HOLD_CYCLES+1);
 logic [LW-1:0] misses;
 logic [HW-1:0] good_age;
 logic hold_active;
 logic have_frame,usable;
 wire incoming_usable=frame_good && (bypass ? row_valid[2] : &row_valid);
 // No dropout hold in bypass: SW0 is the plain loop for R9.
 wire can_hold=HOLD_FRAMES>0 && !bypass && frame_good && good_frames>=RW'(RECOVER_FRAMES) &&
               misses<LW'(HOLD_FRAMES) && good_age<HW'(HOLD_CYCLES);
 logic [2:0] saved_valid;
 logic saved_good;
 logic signed [15:0] saved_basic,saved_advanced,saved_heading;
 integer slowdown;
 // States: INIT 0, BASIC 1, ADVANCED 2, LINE_LOST 3, SENSOR_FAULT 4,
 // OBSTACLE_STOP 5, E_STOP 6. The checks below choose the state and whether to stop.
 always_comb begin
  usable=saved_good && (bypass ? saved_valid[2] : &saved_valid);
  slowdown=saved_heading<0 ? -(int'(saved_heading))/2 : int'(saved_heading)/2;
  if(slowdown>40) slowdown=40;
  state=0;inhibit=1;steering=0;speed=0;
  if(reset || stopped || stop_event) state=6;
  else if(sensor_required && sensor_fault) state=4;
  else if(sensor_required && obstacle) state=5;
  else if(!have_frame) state=0;
  else if(age>=AW'(FRAME_TIMEOUT) || (hold_active && good_age>=HW'(HOLD_CYCLES)) || !usable || good_frames<RW'(RECOVER_FRAMES)) state=3;
  else begin
   state=hold_active ? 4'd7 : (bypass ? 4'd1 : 4'd2);inhibit=0;
   steering=bypass ? saved_basic : saved_advanced;
   speed=bypass ? 8'(BASE_SPEED) : 8'(BASE_SPEED-slowdown);
  end
 end
 always_ff @(posedge clk) begin
  if(reset) begin
   age<=AW'(FRAME_TIMEOUT);good_frames<=0;have_frame<=0;
   misses<=0;good_age<=HW'(HOLD_CYCLES);hold_active<=0;
   saved_valid<=0;saved_good<=0;saved_basic<=0;saved_advanced<=0;saved_heading<=0;
  end else begin
   if(age<AW'(FRAME_TIMEOUT)) age<=age+1'b1;
   if(good_age<HW'(HOLD_CYCLES))good_age<=good_age+1'b1;
   if(age>=AW'(FRAME_TIMEOUT) || (hold_active && good_age>=HW'(HOLD_CYCLES)) || stopped || stop_event ||
      (sensor_required && (sensor_fault || obstacle))) begin
    good_frames<=0;misses<=0;hold_active<=0;
    if(stopped || stop_event) have_frame<=0;
   end
   if(feature_valid) begin
    age<=0;
    if(incoming_usable || !can_hold) begin
     saved_good<=frame_good;saved_valid<=row_valid;
     saved_basic<=basic_error;saved_advanced<=advanced_error;saved_heading<=heading;
    end
    if(!stopped && !stop_event && !(sensor_required && (sensor_fault || obstacle))) begin
     have_frame<=1;
     if(incoming_usable) begin
      misses<=0;good_age<=0;hold_active<=0;
      // After a timeout, restart the good-frame count at one.
      if(age>=AW'(FRAME_TIMEOUT) || (hold_active && good_age>=HW'(HOLD_CYCLES))) good_frames<=RW'(1);
      else if(good_frames<RW'(RECOVER_FRAMES)) good_frames<=good_frames+1'b1;
     end else if(can_hold) begin
      misses<=misses+1'b1;hold_active<=1;
     end else begin good_frames<=0;misses<=0;hold_active<=0;end
    end
   end
  end
 end
endmodule
