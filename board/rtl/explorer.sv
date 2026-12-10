// Follow the tape; canonical LEFT/RIGHT come from physical blue/red on V31+.
// Physical green supplies STOP. Mixed direction colours never choose a turn.
module card_maze #(parameter integer CLKS_PER_MS=50000,PREPLACED=0,AXLE_ADVANCE_MS=540,WAIT_ADVANCE_MS=AXLE_ADVANCE_MS,TURN_MIN_MS=100,TURN_MAX_MS=2500,CARD_TTL_MS=2500,
 SETTLED_CAPTURE=0,SETTLE_MS=200,TRIM_PULSE_MS=80,GUIDED_BRANCH=1)(
 input logic clk,reset,enable,stopped,fault,frame_event,good,red,near_bar,centered,
 input logic turn_line,input logic [8:0] turn_position,input logic signed [15:0] turn_error,
 input logic [2:0] branches,card,
 input logic [127:0] branch_geometry,
 input logic signed [15:0] follow_left,follow_right,
 output logic signed [15:0] left,right,
 output logic inhibit,output logic [3:0] state,output logic [2:0] choice,
 output logic [7:0] visits);
 localparam logic [3:0] IDLE=0,FOLLOW=1,APPROACH=2,TURN=3,RECOVER=4,GOAL=5,FAIL=6;
 logic [$clog2(CLKS_PER_MS+1)-1:0] divider;
 logic [13:0] elapsed,age,card_age;
 logic [2:0] last_branch,last_card,options;
 logic [1:0] stable,clear_count,red_count,center_count;
 logic saw_bar,armed;
 logic [2:0] pending_card;
 logic [1:0] card_count;
 logic card_armed,turn_left_line,wait_before_approach,approach_from_rest;
 // Separate first sight/braking from the final stable-line handover. The
 // wheel/chassis keeps rotating after a zero UART command has been sent.
 logic [1:0] capture_phase;
 logic [9:0] capture_ms;
 logic trim_right;
 logic [8:0] capture_last_position;
 logic capture_position_seen;
 wire capture_stationary=capture_position_seen &&
  int'(turn_position)-int'(capture_last_position)>=-8 &&
  int'(turn_position)-int'(capture_last_position)<=8;
 wire early_exit=turn_line && (centered || (choice==1 ? turn_position<=144:turn_position>=176));
 wire single_card_last=(last_card==1 || last_card==4);
 wire single_card=(card==1 || card==4);
 wire tick=divider==($clog2(CLKS_PER_MS+1))'(CLKS_PER_MS-1);
 wire allowed=(card==1 || card==4) && ((card & options)!=0);
 function automatic logic multiple_exits(input logic [2:0] exits);
  multiple_exits=((exits & 3'b101)==3'b101);
 endfunction
 // This course only has left/right forks. An apparent forward stem plus
 // one side belongs to normal following, including oblique bends.
 wire junction_ready=armed && multiple_exits(branches) &&
  (stable==3 || (PREPLACED!=0 && frame_event && multiple_exits(branches & last_branch)));
 // A visible conflicting/mixed card vetoes an old remembered instruction.
 wire pending_conflict=pending_card!=0 && card!=0 && card!=pending_card;
 wire junction_card_ready=pending_card!=0 && card_age<14'(CARD_TTL_MS) && !pending_conflict && ((pending_card & (branches | last_branch))!=0);

 // Guided branch payload and card bits are published together on frame_event.
 // Valid certifies a connected labelled arm. Unique/aligned certify handover
 // to the ordinary 120/180 tracker and may be clear at a genuine fork seed.
 localparam logic [1:0] G_ARC=0,G_PIVOT=1,G_BRAKE=2;
 localparam logic [2:0] G_NO_FAILURE=0,G_LOST=1,G_DEADLINE=2,G_FAULT=3;
 localparam integer GUIDE_CARD_MS=CARD_TTL_MS,GUIDE_FRAME_MS=120,GUIDE_LOSS_MS=250,GUIDE_TOTAL_MS=8000;
 logic [1:0] guide_phase;
 logic [2:0] guide_failure;
 logic [7:0] guide_epoch;
 logic guide_epoch_seen,guide_frame_seen,guide_proven,guide_pivot_right;
 logic [15:0] guide_frame_id,guide_next_frame_id;
 logic [8:0] guide_previous_near,guide_previous_far;
 logic guide_previous_aligned;
 logic [10:0] guide_gap_ms;
 logic [10:0] guide_camera_age;
 logic [2:0] guide_recovery_frames;
 logic guide_turn_started,guide_departed;
 logic [1:0] guide_clear_frames;
 logic [8:0] guide_recovery_position;
 logic [11:0] guide_phase_ms;
 logic [7:0] guide_pipeline;
 logic signed [15:0] guide_left,guide_right;
 logic [3:0] guide_steering;
 wire guide_active=state==APPROACH || state==TURN;
 // A missing label never authorizes translation. Brake, look toward the
 // chosen side, sweep across it, return, then stay stopped. UART and chassis
 // settling are allowed between pulses. The whole transaction is bounded.
 wire guide_search_pulse=(guide_gap_ms>=200 && guide_gap_ms<280) ||
                         (guide_gap_ms>=480 && guide_gap_ms<640) ||
                         (guide_gap_ms>=840 && guide_gap_ms<920);
 wire guide_search_right=(choice==4) ^ (guide_gap_ms>=480 && guide_gap_ms<640);
 wire guide_recovery_still=int'(turn_position)-int'(guide_recovery_position)>=-8 &&
                           int'(turn_position)-int'(guide_recovery_position)<=8;
 wire guide_fresh=frame_event && (!guide_frame_seen || branch_geometry[15:0]!=guide_frame_id);
 wire guide_consecutive=guide_frame_seen && branch_geometry[15:0]==guide_next_frame_id && guide_pipeline==0;
 wire guide_qualifies=card_armed && guide_consecutive && single_card && card==last_card && card_count>=2;
 wire [2:0] guide_request=guide_qualifies ? card:pending_card;
 wire guide_card_ready=card_armed && (guide_request==1 || guide_request==4) &&
  (guide_qualifies || card_age<14'(GUIDE_CARD_MS)) && (card==0 || card==guide_request);
 wire guide_use_right=guide_active ? choice==4:guide_request==4;
 wire guide_fit_valid=guide_use_right ? branch_geometry[25]:branch_geometry[24];
 wire [8:0] guide_far_x=guide_use_right ? branch_geometry[74:66]:branch_geometry[40:32];
 wire [7:0] guide_far_y=guide_use_right ? branch_geometry[82:75]:branch_geometry[48:41];
 wire [8:0] guide_near_x=guide_use_right ? branch_geometry[91:83]:branch_geometry[57:49];
 wire [7:0] guide_near_y=guide_use_right ? branch_geometry[99:92]:branch_geometry[65:58];
 wire guide_seeded=branch_geometry[30];
 wire guide_fork=branch_geometry[31];
 wire guide_recovery_line=guide_turn_started && !guide_fork && turn_line;
 // The split can leave the camera before a new merge row is published.
 // Require the WHOLE selected arm to be near, not just its near endpoint
 // (which also belongs to a distant fork's incoming stem). Current validity
 // and identity are still checked by guide_raw_current before motion/stage.
 wire guide_close_arm=guide_seeded && guide_fit_valid &&
  branch_geometry[116:109]>=104 && guide_far_y>=120 && guide_near_y>=200;
 wire guide_at_turn=(guide_fork && branch_geometry[116:109]>=160) || guide_close_arm;
 function automatic logic guide_fit_ok(input logic [8:0] fx,nx,input logic [7:0] fy,ny);
  guide_fit_ok=fx<320 && nx<320 && fy>=8 && ny<=224 && {1'b0,ny}>={1'b0,fy}+9'd8;
 endfunction
 wire guide_raw_commit=guide_card_ready && guide_fork && guide_seeded && guide_fit_valid &&
  guide_fit_ok(guide_far_x,guide_near_x,guide_far_y,guide_near_y) &&
  (!guide_epoch_seen || branch_geometry[23:16]!=guide_epoch);

 // Brake directly on the raw active label's evidence. This path never waits
 // for the arithmetic or depends on the uncommitted card-selection mux.
 wire guide_chosen_right=choice==4;
 wire [8:0] guide_active_far_x=guide_chosen_right ? branch_geometry[74:66]:branch_geometry[40:32];
 wire [7:0] guide_active_far_y=guide_chosen_right ? branch_geometry[82:75]:branch_geometry[48:41];
 wire [8:0] guide_active_near_x=guide_chosen_right ? branch_geometry[91:83]:branch_geometry[57:49];
 wire [7:0] guide_active_near_y=guide_chosen_right ? branch_geometry[99:92]:branch_geometry[65:58];
 wire guide_raw_current=guide_fresh && good && guide_seeded &&
  (guide_chosen_right ? branch_geometry[25]:branch_geometry[24]) &&
  guide_fit_ok(guide_active_far_x,guide_active_near_x,guide_active_far_y,guide_active_near_y) &&
  (branch_geometry[23:16]==guide_epoch ||
   // During approach a newly proven fork relabels LEFT/RIGHT by geometry.
   // Its far endpoint can extend by >100px while the stem stays connected.
   // An endpoint-length change is not loss of the selected direction.
   (state==APPROACH && guide_fork) ||
   (guide_active_near_x>=guide_previous_near && guide_active_near_x-guide_previous_near<=48 ||
    guide_active_near_x<guide_previous_near && guide_previous_near-guide_active_near_x<=48) &&
   (guide_active_far_x>=guide_previous_far && guide_active_far_x-guide_previous_far<=48 ||
    guide_active_far_x<guide_previous_far && guide_previous_far-guide_active_far_x<=48));
 wire guide_raw_handoff=(state==TURN || guide_at_turn) &&
  !guide_fork && (guide_chosen_right ? branch_geometry[27]:
                                       branch_geometry[26]);

 // Latch one mailbox event as a coherent context. A newer event flushes the
 // old result, including a duplicate or bad frame that cannot steer. Data
 // registers can run continuously because only a completed token is used.
 logic [2:0] guide_sample_card,guide_sample_request;
 logic [7:0] guide_sample_epoch,guide_sample_far_y,guide_sample_near_y;
 logic [8:0] guide_sample_far_x,guide_sample_near_x,guide_sample_stem_x;
 logic guide_sample_consecutive,guide_sample_qualifies,guide_sample_fork,guide_sample_commit;
 logic guide_sample_current,guide_sample_handoff,guide_sample_branch,guide_sample_blend;
 wire guide_apply=guide_pipeline[7] && !frame_event;
 wire guide_commit=guide_apply && guide_sample_commit;
 wire guide_current=guide_apply && guide_sample_current;

 // Look at image row 120 within the observed arm. Scale errors by actual
 // endpoint separation, which avoids dividing by short or variable baselines.
 wire [7:0] guide_look_y=guide_sample_far_y>120 ? guide_sample_far_y:
  guide_sample_near_y<120 ? guide_sample_near_y:8'd120;
 logic signed [8:0] guide_reach,guide_dy;
 logic signed [9:0] guide_dx,guide_arm_offset,guide_stem_offset;
 logic signed [18:0] guide_arm_product,guide_heading_product,guide_stem_error;
 logic signed [18:0] guide_heading_raw,guide_heading_cap,guide_linear_error,guide_heading_error,guide_arm_error;
 logic signed [19:0] guide_error;
 logic [19:0] guide_abs_error;
 logic guide_direction_positive,guide_slope_right,guide_slope_steep;
 wire [19:0] guide_scale={11'd0,guide_dy[8:0]};
 wire [9:0] guide_abs_dx=guide_dx<0 ? $unsigned(-guide_dx):$unsigned(guide_dx);
 logic guide_rightward,guide_large_angle;
 logic [6:0] guide_arc;
 wire signed [15:0] guide_delta=guide_rightward ? $signed({9'd0,guide_arc}):-$signed({9'd0,guide_arc});
 wire guide_keep_pivot=guide_large_angle && guide_rightward==guide_pivot_right;
 wire signed [9:0] guide_near_shift=$signed({1'b0,guide_sample_near_x})-$signed({1'b0,guide_previous_near});
 wire signed [9:0] guide_far_shift=$signed({1'b0,guide_sample_far_x})-$signed({1'b0,guide_previous_far});
 wire guide_stationary=guide_sample_consecutive && guide_previous_aligned &&
  guide_near_shift>=-10'sd8 && guide_near_shift<=10'sd8 && guide_far_shift>=-10'sd8 && guide_far_shift<=10'sd8;

 always_ff @(posedge clk)begin
  if(reset || !enable || stopped)guide_pipeline<=0;
  else if(GUIDED_BRANCH!=0)begin
   guide_pipeline<={guide_pipeline[6:0],1'b0};
   if(frame_event)begin
    guide_pipeline<={7'd0,guide_fresh && good};
    if(guide_fresh && good)begin
     guide_sample_card<=card;guide_sample_request<=guide_request;guide_sample_epoch<=branch_geometry[23:16];
     guide_sample_consecutive<=guide_consecutive;guide_sample_qualifies<=guide_qualifies;guide_sample_fork<=guide_fork;
     guide_sample_commit<=guide_raw_commit;guide_sample_current<=guide_raw_current;guide_sample_handoff<=guide_raw_handoff;
     guide_sample_far_x<=guide_far_x;guide_sample_far_y<=guide_far_y;
     guide_sample_near_x<=guide_near_x;guide_sample_near_y<=guide_near_y;guide_sample_stem_x<=branch_geometry[108:100];
     // APPROACH already steers. The visual stage changes only its blend.
     guide_sample_branch<=state==TURN || guide_at_turn;
     guide_sample_blend<=0; // approach follows the incoming stem until the near gate
    end
   end
   // Capture, deltas, products, linear/heading sum, arm sum, blend,
   // magnitude, steering bin. The FSM consumes the bin on the next edge.
   guide_dy<=$signed({1'b0,guide_sample_near_y})-$signed({1'b0,guide_sample_far_y});
   guide_reach<=$signed({1'b0,guide_sample_near_y})-$signed({1'b0,guide_look_y});
   guide_dx<=$signed({1'b0,guide_sample_far_x})-$signed({1'b0,guide_sample_near_x});
   guide_arm_offset<=$signed({1'b0,guide_sample_near_x})-10'sd160;
   guide_stem_offset<=$signed({1'b0,guide_sample_stem_x})-10'sd160;

   guide_arm_product<=guide_arm_offset*guide_dy;
   guide_heading_product<=guide_dx*guide_reach;
   guide_stem_error<=guide_stem_offset*guide_dy;
   // Clamp the eight-row heading lead to 24px for short shallow fits.
   guide_heading_raw<=19'(guide_dx)<<<3;
   guide_heading_cap<=(19'(guide_dy)<<<4)+(19'(guide_dy)<<<3);
   guide_linear_error<=guide_arm_product+guide_heading_product;
   guide_heading_error<=guide_heading_raw>guide_heading_cap ? guide_heading_cap:
    guide_heading_raw< -guide_heading_cap ? -guide_heading_cap:guide_heading_raw;
   guide_arm_error<=guide_linear_error+guide_heading_error;
   guide_error<=guide_sample_branch ? guide_arm_error*20'sd2:
    guide_sample_blend ? guide_arm_error+guide_stem_error:guide_stem_error*20'sd2;
   guide_abs_error<=guide_error<0 ? $unsigned(-guide_error):$unsigned(guide_error);
   guide_direction_positive<=guide_error>0;
   guide_slope_right<=guide_dx>0;
   guide_slope_steep<=guide_abs_dx>={guide_dy[8:0],1'b0};
   guide_rightward<=guide_direction_positive;
   guide_arc<=guide_abs_error>=(guide_scale<<7) ? 7'd70:
    guide_abs_error>=(guide_scale<<6) ? 7'd52:guide_abs_error>=(guide_scale<<5) ? 7'd34:
    guide_abs_error>=(guide_scale<<4) ? 7'd18:7'd0;
   guide_large_angle<=guide_sample_branch && guide_abs_error>=(guide_scale<<6) &&
    guide_slope_steep && guide_slope_right==guide_direction_positive;
  end
 end

 always_comb begin
  left=0;right=0;inhibit=1;
  if(GUIDED_BRANCH!=0)begin
   if(enable && !reset && !stopped && !fault && !red && good)begin
    if(state==FOLLOW)begin
     left=follow_left;right=follow_right;inhibit=0;
    end
    else if(guide_active && guide_proven && age<14'(GUIDE_TOTAL_MS) && guide_gap_ms<11'(GUIDE_FRAME_MS) &&
            !(frame_event && (!guide_raw_current || guide_raw_handoff)))begin
     if(guide_phase==G_ARC)begin left=guide_left;right=guide_right;inhibit=0;end
     else if(guide_phase==G_PIVOT)begin left=guide_pivot_right ? 16'sd180:-16'sd180;right=-left;inhibit=0;end
    end
    else if(guide_active && age<14'(GUIDE_TOTAL_MS) &&
            (!guide_proven || guide_gap_ms>=11'(GUIDE_FRAME_MS)) &&
            guide_search_pulse && guide_camera_age<11'(GUIDE_FRAME_MS) &&
            !guide_recovery_line && !(frame_event && !guide_fresh))begin
     left=guide_search_right ? 16'sd180:-16'sd180;right=-left;inhibit=0;
    end
   end
  end
 end
 always_ff @(posedge clk)begin
  if(reset || !enable || stopped)begin
   state<=IDLE;divider<=0;elapsed<=0;age<=0;card_age<=0;choice<=0;options<=0;visits<=0;
   stable<=0;clear_count<=0;red_count<=0;center_count<=0;saw_bar<=0;armed<=1;
   last_branch<=0;last_card<=0;pending_card<=0;card_count<=0;card_armed<=1;turn_left_line<=0;wait_before_approach<=0;approach_from_rest<=0;
   capture_phase<=0;capture_ms<=0;trim_right<=0;
   capture_last_position<=160;capture_position_seen<=0;
   guide_phase<=G_ARC;guide_failure<=G_NO_FAILURE;guide_epoch<=0;
   guide_epoch_seen<=0;guide_frame_seen<=0;guide_frame_id<=0;guide_next_frame_id<=0;guide_proven<=0;
   guide_pivot_right<=0;guide_previous_near<=160;guide_previous_far<=160;guide_previous_aligned<=0;
   guide_gap_ms<=0;guide_camera_age<=0;guide_phase_ms<=0;guide_left<=0;guide_right<=0;guide_steering<=0;
   guide_recovery_frames<=0;guide_turn_started<=0;guide_departed<=0;
   guide_clear_frames<=0;guide_recovery_position<=160;
  end else begin
   divider<=tick ? 0:divider+1'b1;
   if(GUIDED_BRANCH!=0)begin
    if(guide_fresh)begin
     guide_frame_seen<=1;guide_frame_id<=branch_geometry[15:0];
     guide_next_frame_id<=branch_geometry[15:0]+16'd1;
    end
    // The consumed strip can leave while the wheels are still turning.
    // Remember that clearance, but release the transaction only at handoff.
    if(frame_event && !card_armed)begin
     if(guide_fresh && good && guide_fork)begin
      guide_departed<=0;guide_clear_frames<=0;
     end else if(guide_fresh && good && guide_consecutive && card==0 && !guide_fork)begin
      if(guide_clear_frames<3)guide_clear_frames<=guide_clear_frames+1'b1;
      if(guide_clear_frames>=2)guide_departed<=1;
     end else if(!guide_departed)guide_clear_frames<=0;
    end
    if(tick)begin
     if(!(&guide_camera_age))guide_camera_age<=guide_camera_age+1'b1;
     if(guide_active)begin
      if(!(&age))age<=age+1'b1;
      if(!(&guide_gap_ms))guide_gap_ms<=guide_gap_ms+1'b1;
      if(!(&guide_phase_ms))guide_phase_ms<=guide_phase_ms+1'b1;
     end
     if(pending_card!=0 && card_age<14'(GUIDE_CARD_MS))card_age<=card_age+1'b1;
    end
    if(guide_fresh && good)guide_camera_age<=0;
    if(red)begin
     state<=GOAL;pending_card<=0;choice<=0;guide_proven<=0;
    end else if(state!=GOAL && state!=FAIL)begin
     if(fault)begin
      state<=FAIL;pending_card<=0;guide_proven<=0;guide_failure<=G_FAULT;
     end else case(state)
      IDLE,FOLLOW:begin
       if(pending_card!=0 && card_age>=14'(GUIDE_CARD_MS))pending_card<=0;
       if(guide_fresh && good && pending_conflict)pending_card<=0;
       if(guide_apply)begin
        state<=FOLLOW;last_card<=guide_sample_card;
        if(card_armed)begin
         if(guide_sample_card==1 || guide_sample_card==4)begin
          if(guide_sample_card==last_card && guide_sample_consecutive)begin
           if(card_count!=3)card_count<=card_count+1'b1;
           if(guide_sample_qualifies)begin pending_card<=guide_sample_card;card_age<=0;end
          end else begin
           card_count<=1;
           if(guide_sample_card!=pending_card)pending_card<=0;
          end
         end else begin
          card_count<=0;
          if(guide_sample_card!=0)pending_card<=0;
         end
        end else begin
         // A consumed strip must clear the camera before another command can
         // qualify. Release the old epoch only after qualified departure.
         card_count<=0;
         if(guide_departed && !guide_sample_fork)begin
          armed<=1;card_armed<=1;guide_epoch_seen<=0;
         end
        end
        if(guide_commit)begin
         state<=APPROACH;choice<=guide_sample_request;options<=guide_sample_request;visits<=visits+1'b1;
         pending_card<=0;card_armed<=0;armed<=0;card_count<=0;
         guide_epoch<=guide_sample_epoch;guide_epoch_seen<=1;guide_proven<=1;
         guide_departed<=0;guide_clear_frames<=0;guide_turn_started<=0;guide_recovery_frames<=0;
         guide_previous_near<=guide_sample_near_x;guide_previous_far<=guide_sample_far_x;
         age<=0;guide_gap_ms<=0;guide_phase_ms<=0;guide_phase<=G_ARC;
         guide_failure<=G_NO_FAILURE;guide_previous_aligned<=0;center_count<=0;
         guide_left<=16'sd70+guide_delta;guide_right<=16'sd70-guide_delta;
         guide_steering<={guide_rightward,guide_arc[6:4]};
        end
       end
      end
      APPROACH,TURN:begin
       if(age>=14'(GUIDE_TOTAL_MS) || guide_gap_ms>=11'd1400)begin
        state<=RECOVER;guide_proven<=0;pending_card<=0;card_count<=0;
        guide_failure<=age>=14'(GUIDE_TOTAL_MS) ? G_DEADLINE:G_LOST;
       end else begin
        if(guide_current)begin
         guide_proven<=1;guide_gap_ms<=0;guide_epoch<=guide_sample_epoch;
         guide_left<=16'sd70+guide_delta;guide_right<=16'sd70-guide_delta;
         guide_steering<={guide_rightward,guide_arc[6:4]};
         guide_previous_near<=guide_sample_near_x;guide_previous_far<=guide_sample_far_x;
         guide_previous_aligned<=guide_sample_handoff;
         if(guide_sample_branch)begin state<=TURN;guide_turn_started<=1;end
        end
        if((frame_event && !guide_raw_current) || (!guide_current && guide_gap_ms>=11'(GUIDE_FRAME_MS)))begin
         guide_proven<=0;guide_previous_aligned<=0;center_count<=0;
         if(guide_phase!=G_BRAKE)begin guide_phase<=G_BRAKE;guide_phase_ms<=0;end
        end else if(guide_raw_current && guide_raw_handoff && guide_phase!=G_BRAKE)begin
         guide_phase<=G_BRAKE;guide_phase_ms<=0;center_count<=0;
        end else case(guide_phase)
         G_ARC:if(guide_current)begin
          if(guide_sample_handoff)begin guide_phase<=G_BRAKE;guide_phase_ms<=0;end
          else if(guide_large_angle)begin
           guide_phase<=G_PIVOT;guide_phase_ms<=0;guide_pivot_right<=guide_rightward;
          end
         end
         G_PIVOT:if(guide_phase_ms>=12'(TRIM_PULSE_MS) || (guide_current && (!guide_keep_pivot || guide_sample_handoff)))begin
          guide_phase<=G_BRAKE;guide_phase_ms<=0;center_count<=0;
         end
         G_BRAKE:if(guide_current && guide_phase_ms>=12'(SETTLE_MS))begin
          if(guide_sample_handoff)begin
           if(guide_stationary)begin
            if(center_count>=1)begin
             state<=FOLLOW;choice<=0;options<=0;last_card<=0;card_count<=0;
             guide_proven<=0;guide_previous_aligned<=0;center_count<=0;
             if(guide_departed)begin card_armed<=1;armed<=1;guide_epoch_seen<=0;end
            end else center_count<=center_count+1'b1;
           end else center_count<=0;
          end else begin
           center_count<=0;guide_phase_ms<=0;
           if(guide_large_angle)begin guide_phase<=G_PIVOT;guide_pivot_right<=guide_rightward;end
           else guide_phase<=G_ARC;
          end
         end
         default:begin guide_phase<=G_BRAKE;guide_phase_ms<=0;end
        endcase
       end
      end
      RECOVER:begin
       // No autonomous motion after the search/deadline budget is spent.
       // Retain choice and ownership while waiting for the outgoing line.
       guide_proven<=0;
      end
      default:begin state<=FAIL;guide_proven<=0;guide_failure<=G_FAULT;end
     endcase
     // The selected label can disappear after a turn. Five fresh visible
     // outgoing-line frames suffice: ordinary following corrects offset/angle.
     // The incoming stem in APPROACH must never cancel a selected colour.
     if(!fault && (state==TURN || state==RECOVER) && frame_event)begin
      if(guide_fresh && good && guide_consecutive && guide_recovery_line &&
         !guide_proven && (state==RECOVER || guide_gap_ms>=11'(GUIDE_LOSS_MS)))begin
       guide_recovery_position<=turn_position;
       begin
        if(guide_recovery_frames>=4)begin
         state<=FOLLOW;choice<=0;options<=0;last_card<=0;card_count<=0;
         guide_proven<=0;guide_previous_aligned<=0;center_count<=0;guide_recovery_frames<=0;
         if(guide_departed)begin card_armed<=1;armed<=1;guide_epoch_seen<=0;end
        end else guide_recovery_frames<=guide_recovery_frames+1'b1;
       end
      end else guide_recovery_frames<=0;
     end
    end
   end
  end
 end
`ifndef VERILATOR
 // Read-only mission diagnostics over JTAG; no control or motor override.
 wire unused_debug_source;
 snapshot_probes #(.ID("GAME"),.SW(1),.PW(32)) game_debug(.clk(clk),
  .probe({center_count,turn_left_line,saw_bar,wait_before_approach,card_armed,armed,enable,
          fault,stopped,good,centered,near_bar,card,branches,options,pending_card,choice,state}),
  .source(unused_debug_source));
 generate if(GUIDED_BRANCH!=0)begin : guide_debug
  wire unused_guide_source;
  // GDRV [31:29] failure, [28:27] arc/pivot/brake, [26] proof,
  // [25:18] epoch, [17:14] steering sign/magnitude, [13:2] age ms,
  // [1] pivot direction (right=1), [0] transaction active.
  snapshot_probes #(.ID("GDRV"),.SW(1),.PW(32)) probe(.clk(clk),
   .probe({guide_failure,guide_phase,guide_proven,guide_epoch,guide_steering,age[11:0],guide_pivot_right,guide_active}),
   .source(unused_guide_source));
 end endgenerate
`endif
endmodule

