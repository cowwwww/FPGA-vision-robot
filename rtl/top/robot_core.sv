// Connect line detection, steering and stop checks.
// The camera input must provide grayscale pixels in row order.
// IR decoding, SW0 debounce, ultrasonic timing and chassis commands are separate.
// This module has no physical board pin assignments.
module robot_core #(
 parameter integer NEAR_SCALE=224,FAR_SCALE=320, FOLLOW_PROFILE=0,W=320,H=240,XW=$clog2(W),YW=$clog2(H),CW=$clog2(W+1),
 parameter integer CORNER_PIVOT_MAX_CYCLES=95000000,CORNER_APPROACH_CYCLES=26000000,CORNER_MIN_CYCLES=17500000,CORNER_TIMEOUT_CYCLES=200000000,
 parameter integer SETTLED_CORNER=0,CORNER_CAPTURE_MIN_CYCLES=5000000,CORNER_SETTLE_CYCLES=10000000,CORNER_TRIM_CYCLES=4000000,
 // Legacy parameter name retained: now the TOTAL bounded search deadline.
 parameter integer RECOVERY_CREEP_CYCLES=90000000,
 parameter integer FRAME_TIMEOUT=5000000,DISTANCE_TIMEOUT=5000000,RECOVER_FRAMES=3,BASE_SPEED=96,ROBUST_LINE=0,HOLD_FRAMES=0,HOLD_CYCLES=5000000,ROW_FALLBACK=0
)(
 input logic clk,cam_clk,arst,
 input logic pixel_valid,sof,eof,frame_abort,
 input logic [7:0] gray,threshold,
 input logic dark_line,
 input logic [XW-1:0] x,
 input logic [YW-1:0] y,
 input logic stop_event,release_event,bypass,sensor_required,card_driving,
 input logic distance_sample,distance_valid,
 input logic [15:0] distance_mm,
 output logic signed [15:0] motor_left,motor_right,
 output logic inhibited,stopped,cdc_fault,
 output wire hard_inhibited,
 output logic [3:0] nav_state,
 output logic debug_feature_valid,debug_frame_good,
 output logic [2:0] debug_row_valid,debug_junction,
 output logic [3*XW-1:0] debug_centroids,
 output logic [3*CW-1:0] debug_counts,
 output logic [15:0] debug_frame_id,
 output wire [6*XW-1:0] cam_edges,
 output wire [2:0] cam_rows,
 // Frame-grab result words (cam_clk domain), word 0 in the top bits; layout in
 // tools/framegrab_golden.py. Constant until the next frame's first pixel.
 output logic [8*32-1:0] snap_results
);
 localparam integer FW=16+3*CW+9*XW+10;
 wire [3*XW-1:0] debug_left_edges,debug_right_edges;
 logic reset,cam_reset,feature_valid,frame_good,busy;
 logic [2:0] row_valid,junction,clipped;
 logic [2:0] debug_clipped;
 wire [3*XW-1:0] left_edges,right_edges;
 assign cam_edges={right_edges,left_edges};
 assign cam_rows=row_valid;
 logic [3*XW-1:0] centroids;
 logic [3*CW-1:0] counts;
 logic [15:0] frame_id;
 logic [FW-1:0] payload;
 logic cam_overrun;
 (* altera_attribute="-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS", preserve *) logic [1:0] overrun_sync;
 logic signed [15:0] basic_error,advanced_error,heading,curvature,steering;
 logic [7:0] speed;
 logic [2:0] control_valid;
 logic signed [15:0] control_basic,control_advanced,control_heading;
 integer fallback_target,follow_target;
 integer en,em,ef,shape_error;
 logic [4:0] partial_age;
 logic have_full;
 logic pivot_active;
 integer align_offset,align_heading,align_error,align_near,align_far;
 logic [1:0] aligned_frames;
 always_comb begin
  align_offset=int'(debug_centroids[XW+:XW])-W/2;
  align_near=(int'(debug_centroids[2*XW+:XW])-W/2)*NEAR_SCALE/256;
  align_far=(int'(debug_centroids[0+:XW])-W/2)*FAR_SCALE/256;
  // Normalize perspective before separating heading from lateral position.
  if(&debug_row_valid)align_heading=(align_far-align_near)/2;
  else if(debug_row_valid[2:1]==2'b11)align_heading=align_offset-align_near;
  else align_heading=align_far-align_offset;
  // Aim towards the line while allowing a slow arc to remove lateral offset.
  // Rotation alone cannot centre a parallel, displaced ground line.
  align_error=align_heading+align_offset*5/4;
  if(FOLLOW_PROFILE==5)begin
   // User-selected image-vertical tracking: position is free within x80..240.
   if(&debug_row_valid)align_heading=(int'(debug_centroids[0+:XW])-int'(debug_centroids[2*XW+:XW]))/2;
   else if(debug_row_valid[2:1]==2'b11)align_heading=int'(debug_centroids[XW+:XW])-int'(debug_centroids[2*XW+:XW]);
   else align_heading=int'(debug_centroids[0+:XW])-int'(debug_centroids[XW+:XW]);
   align_error=align_heading*2;
   if(align_offset>80)align_error=align_error+(align_offset-80)*2;
   if(align_offset< -80)align_error=align_error+(align_offset+80)*2;
  end
 end
 always_ff @(posedge clk)begin
  if(reset || stopped || stop_event || inhibited)aligned_frames<=0;
  else if(debug_feature_valid)begin
   if(shape_full && align_error>=-(FOLLOW_PROFILE==5 ? 16:30) && align_error<=(FOLLOW_PROFILE==5 ? 16:30) && align_heading>=-(FOLLOW_PROFILE==5 ? 8:18) && align_heading<=(FOLLOW_PROFILE==5 ? 8:18))begin
    if(aligned_frames<3)aligned_frames<=aligned_frames+1'b1;
   end else aligned_frames<=0;
  end
 end
 always_ff @(posedge clk)begin
  if(reset || stopped || stop_event)pivot_active<=0;
  else if(debug_feature_valid)begin
   if(!debug_frame_good || !control_valid[2])pivot_active<=0;
   else if(FOLLOW_PROFILE>=4)begin
    if(!shape_full || align_error>70 || align_error< -70 || align_heading>(FOLLOW_PROFILE==5 ? 24:35) || align_heading< -(FOLLOW_PROFILE==5 ? 24:35))pivot_active<=1;
    else if(aligned_frames>=2)pivot_active<=0;
   end
   else if(control_basic>=60 || control_basic<=-60)pivot_active<=1;
   else if(control_basic>=-35 && control_basic<=35)pivot_active<=0;
  end
 end
 wire shape_full=debug_row_valid[1] && (debug_row_valid[2] || debug_row_valid[0]);
 always_ff @(posedge clk)begin
  if(reset || stopped || stop_event)begin partial_age<=31;have_full<=0;end
  else if(debug_feature_valid)begin
   if(!debug_frame_good)begin have_full<=0;partial_age<=31;end
   else if(shape_full)begin have_full<=1;partial_age<=0;end
   else if(partial_age<31)partial_age<=partial_age+1'b1;
  end
 end

 // PROFILE6: steer on visible stripe geometry. A short single-row recovery
 // requires a recent two-row aim to the same side and never bridges a blank.
 localparam integer EDGE_RECOVERY_FRAMES=5;
 wire track_near_mid=debug_row_valid[2] && debug_row_valid[1] && !debug_junction[2] && !debug_junction[1];
 wire track_pair=track_near_mid || (!debug_junction[1] && !debug_junction[0] && debug_row_valid[1] && debug_row_valid[0]);
 logic track_recent,track_right;
 logic [2:0] track_partial_frames;
 integer track_offset,track_heading,track_error,track_single;
 // Use current visible near/middle tape, even after stopping. Never coast
 // on a stored line or steer from an isolated far reflection.
 wire track_single_ok=!track_pair &&
  ((debug_row_valid[2] && !debug_junction[2]) || (debug_row_valid[1] && !debug_junction[1]));
 always_comb begin
  track_offset=align_offset;
  track_heading=align_heading;
  if(track_near_mid)begin
   track_offset=align_near;
   track_heading=align_offset-align_near;
  end
  if(!debug_row_valid[1])begin
   track_offset=(align_near+align_far)/2;
   track_heading=(align_far-align_near)/2;
  end
  track_error=track_heading+track_offset*5/4;
  track_single=debug_row_valid[2] ? align_near : (debug_row_valid[1] ? align_offset : align_far);
 end
 always_ff @(posedge clk)begin
  if(!corner_safe)begin
   track_recent<=0;track_right<=0;track_partial_frames<=0;
  end else if(debug_feature_valid)begin
   if(track_pair && !(|debug_junction))begin
    track_recent<=track_error>=W/8 || track_error<= -(W/8);
    track_right<=track_error>0;track_partial_frames<=0;
   end else if(track_single_ok)track_partial_frames<=track_partial_frames+1'b1;
   else track_recent<=0;
  end
 end

 // Only a wide, stem-connected side branch permits a turn across blank frames.
 localparam integer CAW=$clog2(CORNER_TIMEOUT_CYCLES+1),FAW=$clog2(FRAME_TIMEOUT+1);
 logic corner_active,corner_right,corner_locked,corner_left_old,corner_seen_frame,corner_bad_sequence;
 logic [CAW-1:0] corner_age,corner_phase_age;
 logic [1:0] corner_phase;
 logic corner_trim,corner_trim_right;
 logic [CAW-1:0] corner_capture_age;
 logic corner_settle_seen;
 logic [XW-1:0] corner_settle_position;
 logic [XW-1:0] corner_stem;
 logic [CW-1:0] corner_stem_width;
 logic corner_near_bar,corner_ambiguous;
 logic [1:0] corner_clear,corner_ambiguous_frames;
 logic [FAW-1:0] corner_frame_age;
 logic [15:0] corner_last_id;
 logic [1:0] corner_votes,corner_reacquire,corner_recover;
 logic last_corner_right;
 logic signed [2:0] corner_evidence,far_bar,mid_bar,near_bar;
 function automatic logic signed [2:0] bar_side(input integer stem,min_width,l,r,hits);
  integer span;
  begin
   span=r-l+1;
   bar_side=0;
   // One dense run. Its short end must meet the stem, including when the long
   // end is still in view. A bar extending substantially both ways is a fork.
   if(hits>=W/4 && hits<=span && hits+4>=span)begin
    // A full-width row cannot prove a direction even if the remembered
    // stem is near an image edge. Other dense one-sided bars may exceed240px.
    if((l<=3 && r>=W-4) || (l<stem-W/5 && r>stem+W/5))bar_side=2;
    else if(hits>=min_width)begin
     if(r>=stem+W/4 && l>=stem-W/5 && l<=stem+W/12)bar_side=1;
     if(l<=stem-W/4 && r>=stem-W/12 && r<=stem+W/5)bar_side=-1;
    end
   end
  end
 endfunction
 wire corner_sequence_bad=debug_feature_valid && corner_seen_frame && debug_frame_id!=16'(corner_last_id+1'b1);
 wire corner_stream_bad=corner_frame_age>=FAW'(FRAME_TIMEOUT) || !debug_frame_good ||
  (FOLLOW_PROFILE==6 && (debug_feature_valid ? corner_sequence_bad : corner_bad_sequence));
 wire corner_safe=!arst && !reset && !stopped && !stop_event && !cdc_fault &&
  !(sensor_required && (sensor_fault || obstacle)) && !corner_stream_bad;
 assign hard_inhibited=!corner_safe;
 // Ordinary line loss: brake, briefly look towards the last measured line,
 // look across to the other side, then return towards the original heading.
 // At 50 MHz the 1.8 s budget contains 90/180/90 ms pivot pulses separated
 // by long brake intervals for command transport and chassis settling.
 // Blank ground and a one-frame flash never start a second attempt.
 localparam integer RCW=$clog2(RECOVERY_CREEP_CYCLES+1);
 localparam integer SEARCH_TICK=RECOVERY_CREEP_CYCLES/20;
 logic search_active,search_armed,search_hold,search_last_right,search_direction_right;
 logic [2:0] search_good_frames;
 logic [RCW-1:0] search_age;
 logic [XW-1:0] search_last_position;
 logic signed [15:0] search_last_heading;
 wire search_visible=track_pair || track_single_ok;
 wire search_pair=track_pair && !(|debug_junction);
 wire search_stable=search_good_frames==0 ||
  (int'(debug_centroids[XW+:XW])-int'(search_last_position)>=-12 &&
   int'(debug_centroids[XW+:XW])-int'(search_last_position)<=12 &&
   track_heading-int'(search_last_heading)>=-12 && track_heading-int'(search_last_heading)<=12);
 wire search_first=search_age>=RCW'(2*SEARCH_TICK) && search_age<RCW'(3*SEARCH_TICK);
 wire search_other=search_age>=RCW'(7*SEARCH_TICK) && search_age<RCW'(9*SEARCH_TICK);
 wire search_return=search_age>=RCW'(13*SEARCH_TICK) && search_age<RCW'(14*SEARCH_TICK);
 wire search_right=search_other ? !search_direction_right:search_direction_right;
 wire recovery_search=FOLLOW_PROFILE==6 && search_active && corner_safe &&
  !card_driving && !corner_active && !corner_locked && !corner_blocked &&
  !(|debug_junction) && !search_visible && (search_first || search_other || search_return);
 always_ff @(posedge clk)begin
  if(reset)begin
   search_active<=0;search_armed<=0;search_hold<=0;search_last_right<=1;search_direction_right<=1;
   search_good_frames<=0;search_age<=0;search_last_position<=0;search_last_heading<=0;
  end else if(!corner_safe)begin
   search_active<=0;search_armed<=0;search_good_frames<=0;search_age<=0;
   // Keep the post-loss hold through a fault or stop until fresh line proof.
  end else if(card_driving || corner_active)begin
   search_active<=0;search_armed<=0;search_hold<=0;search_good_frames<=0;search_age<=0;
  end else if(corner_blocked || corner_locked || (|debug_junction))begin
   search_active<=0;search_armed<=0;search_good_frames<=0;search_age<=0;
  end else begin
   if(search_active)begin
    if(search_age>=RCW'(RECOVERY_CREEP_CYCLES-1))begin search_active<=0;search_age<=0;end
    else search_age<=search_age+1'b1;
   end
   if(debug_feature_valid)begin
    if(search_pair)begin
     search_last_position<=debug_centroids[XW+:XW];search_last_heading<=16'(track_heading);
     if(track_error!=0)search_last_right<=track_error>0;
     if(!search_stable)search_good_frames<=1;
     else begin
      if(search_good_frames<5)search_good_frames<=search_good_frames+1'b1;
      if(search_good_frames>=4)begin
       search_armed<=1;search_hold<=0;search_active<=0;search_age<=0;
      end
     end
    end else begin
     search_good_frames<=0;
     if(!search_visible)search_hold<=1;
     if(FOLLOW_PROFILE==6 && search_armed && !(|debug_row_valid))begin
      search_active<=1;search_armed<=0;search_age<=0;search_direction_right<=search_last_right;
     end
    end
   end
  end
 end
 wire corner_centred=debug_row_valid[2] && debug_row_valid[1] && !(|debug_junction) && align_heading>=-30 && align_heading<=30 &&
  align_offset>=-60 && align_offset<=60 && debug_centroids[2*XW+:XW]>=XW'(W/2-64) &&
  debug_centroids[2*XW+:XW]<=XW'(W/2+64);
 // Brake before the outgoing stripe crosses the image centre. Momentum and
 // command transport delay continue turning the chassis after this decision.
 // After capture, ordinary following corrects the observed offset and heading.
 // A near/middle stripe may occupy just one row during a sharp turn. Do not
 // demand centred/vertical geometry before giving that stripe to the follower.
 // Far-only reflections and ambiguous forks still cannot release a turn.
 wire corner_turn_line=(track_pair || track_single_ok) && !(|debug_junction);
 wire corner_settled_centred=debug_row_valid[2] && debug_row_valid[1] && !(|debug_junction) &&
  debug_centroids[2*XW+:XW]>=XW'(W/2-40) && debug_centroids[2*XW+:XW]<=XW'(W/2+40) &&
  align_offset>=-40 && align_offset<=40 &&
  int'(debug_centroids[XW+:XW])-int'(debug_centroids[2*XW+:XW])>=-30 &&
  int'(debug_centroids[XW+:XW])-int'(debug_centroids[2*XW+:XW])<=30;
 wire signed [31:0] corner_capture_offset=debug_row_valid[1] ? align_offset :
  int'(debug_centroids[2*XW+:XW])-W/2;
 wire corner_early_capture=corner_turn_line && (corner_settled_centred ||
  (corner_right ? corner_capture_offset>=16 : corner_capture_offset<=-16));
 wire corner_stationary=corner_settle_seen &&
  int'(debug_centroids[XW+:XW])-int'(corner_settle_position)>=-8 &&
  int'(debug_centroids[XW+:XW])-int'(corner_settle_position)<=8;
 wire corner_capture_now=SETTLED_CORNER!=0 && corner_phase==2 && !corner_trim && corner_left_old &&
  corner_phase_age>=CAW'(CORNER_CAPTURE_MIN_CYCLES) && debug_feature_valid && corner_early_capture;
 wire signed [31:0] corner_trim_error=debug_row_valid[2] ?
  2*int'(debug_centroids[XW+:XW])-int'(debug_centroids[2*XW+:XW])-W/2 :
  2*int'(debug_centroids[0+:XW])-int'(debug_centroids[XW+:XW])-W/2;
 wire [XW-1:0] candidate_stem=corner_active ? corner_stem : debug_centroids[2*XW+:XW];
 wire [CW-1:0] candidate_width=corner_active ? corner_stem_width : debug_counts[2*CW+:CW];
 wire [CW:0] min_bar_width={1'b0,candidate_width}+{3'b0,candidate_width[CW-1:2]}+(CW+1)'(8);
 wire corner_blocked=corner_ambiguous && (!corner_active || corner_phase<2);
 always_comb begin
  far_bar=bar_side(int'(candidate_stem),int'(min_bar_width),int'(debug_left_edges[0+:XW]),int'(debug_right_edges[0+:XW]),int'(debug_counts[0+:CW]));
  mid_bar=bar_side(int'(candidate_stem),int'(min_bar_width),int'(debug_left_edges[XW+:XW]),int'(debug_right_edges[XW+:XW]),int'(debug_counts[CW+:CW]));
  near_bar=bar_side(int'(candidate_stem),int'(min_bar_width),int'(debug_left_edges[2*XW+:XW]),int'(debug_right_edges[2*XW+:XW]),int'(debug_counts[2*CW+:CW]));
  corner_ambiguous=far_bar==2 || mid_bar==2 || near_bar==2 ||
   (far_bar!=0 && mid_bar!=0 && far_bar!=mid_bar);
  corner_near_bar=!corner_ambiguous && near_bar==(corner_right ? 3'sd1 : -3'sd1);
  corner_evidence=0;
  if(debug_row_valid[2] && !debug_clipped[2] && candidate_stem>=XW'(W/4) &&
     candidate_stem<=XW'(3*W/4) && !corner_ambiguous)
   corner_evidence=mid_bar==0 ? far_bar : mid_bar;
 end
 always_ff @(posedge clk)begin
  if(reset || stopped || stop_event)begin
   corner_active<=0;corner_right<=0;corner_locked<=0;corner_left_old<=0;
   corner_age<=0;corner_phase_age<=0;corner_phase<=0;corner_stem<=0;corner_stem_width<=0;
   corner_trim<=0;corner_trim_right<=0;corner_capture_age<=0;
   corner_settle_seen<=0;corner_settle_position<=0;
   corner_frame_age<=FAW'(FRAME_TIMEOUT);corner_seen_frame<=0;corner_bad_sequence<=0;corner_last_id<=0;
   corner_votes<=0;corner_reacquire<=0;corner_recover<=0;last_corner_right<=0;corner_clear<=0;corner_ambiguous_frames<=0;
  end else begin
   if(corner_frame_age<FAW'(FRAME_TIMEOUT))corner_frame_age<=corner_frame_age+1'b1;
   if(corner_active && corner_age<CAW'(CORNER_TIMEOUT_CYCLES))corner_age<=corner_age+1'b1;
   if(corner_active && corner_capture_age<CAW'(CORNER_TIMEOUT_CYCLES))corner_capture_age<=corner_capture_age+1'b1;
   if(SETTLED_CORNER!=0 && corner_active && corner_phase==2 && corner_trim &&
      corner_capture_age>=CAW'(CORNER_TRIM_CYCLES))begin
    corner_phase<=3;corner_trim<=0;corner_capture_age<=0;corner_reacquire<=0;
    corner_settle_seen<=0;
   end
   if(corner_active && !(corner_phase==1 && corner_blocked) && corner_phase_age<CAW'(CORNER_TIMEOUT_CYCLES))corner_phase_age<=corner_phase_age+1'b1;
   if(corner_active && corner_phase==1 && !corner_blocked && corner_ambiguous_frames==0 && corner_phase_age>=CAW'(CORNER_APPROACH_CYCLES))begin
    corner_phase<=2;corner_phase_age<=0;corner_left_old<=0;
   end
   if(debug_feature_valid)begin
    if(corner_active && corner_phase<2 && corner_ambiguous)begin
     if(corner_ambiguous_frames!=3)corner_ambiguous_frames<=corner_ambiguous_frames+1'b1;
    end else corner_ambiguous_frames<=0;
    corner_frame_age<=0;corner_seen_frame<=1;corner_bad_sequence<=corner_sequence_bad;corner_last_id<=debug_frame_id;
    if(debug_frame_good && !corner_sequence_bad)begin
     if(corner_locked)begin
      if(corner_turn_line)begin
       if(corner_recover>=2)begin corner_locked<=0;corner_recover<=0;end
       else corner_recover<=corner_recover+1'b1;
      end else corner_recover<=0;
     end
     if(corner_active)begin
      // Follow lateral alignment of the still-narrow incoming stripe. A
      // frozen centre can turn a genuine L into an apparent two-sided bar.
      // Keep the original WIDTH and stop updating as soon as widening starts.
      if(corner_phase==0 && debug_row_valid[2] && !debug_clipped[2] && near_bar==0 &&
         debug_counts[2*CW+:CW]>=CW'(8) &&
         {1'b0,debug_counts[2*CW+:CW]}<min_bar_width &&
         int'(debug_counts[2*CW+:CW])<=int'(corner_stem_width)+12 &&
         (far_bar==0 || far_bar==(corner_right ? 3'sd1:-3'sd1)) &&
         (mid_bar==0 || mid_bar==(corner_right ? 3'sd1:-3'sd1)))
       corner_stem<=debug_centroids[2*XW+:XW];
      if(corner_phase==0 && corner_near_bar)begin corner_phase<=1;corner_phase_age<=0;end
      // A clipped outgoing stripe can look like three valid rows between
      // the side bar leaving mid and arriving at near. Keep the latched turn.
      if(corner_phase==0 && (&debug_row_valid) && corner_centred && !(|debug_clipped) &&
         corner_evidence==0 && !corner_near_bar)begin
       if(corner_clear>=1)begin corner_active<=0;corner_clear<=0;end
       else corner_clear<=corner_clear+1'b1;
      end else corner_clear<=0;
      if(corner_phase==2 && (!shape_full || align_heading>24 || align_heading< -24))corner_left_old<=1;
      if(SETTLED_CORNER!=0)begin
       if(corner_capture_now)begin
        corner_phase<=3;corner_capture_age<=0;corner_reacquire<=0;
        corner_settle_seen<=0;
       end
       if(corner_phase==3)begin
        corner_settle_seen<=corner_turn_line;
        corner_settle_position<=debug_centroids[XW+:XW];
       end
       if(corner_phase==3 && corner_capture_age>=CAW'(CORNER_SETTLE_CYCLES))begin
        if(corner_turn_line)begin
         // Three fresh consecutive observations after braking; position and
         // angle are follower inputs, never prerequisites for handover.
         if(corner_reacquire>=2)begin corner_active<=0;corner_reacquire<=0;corner_votes<=0;end
         else corner_reacquire<=corner_reacquire+1'b1;
        end else corner_reacquire<=0;
        // Once captured, missing/ambiguous geometry never restarts a blind
        // turn. Remain braked until fresh geometry or the original deadline.
       end
      end else if(corner_phase>=2 && corner_left_old && corner_phase_age>=CAW'(CORNER_MIN_CYCLES) && corner_centred)begin
       corner_phase<=3;
       if(corner_reacquire>=2)begin corner_active<=0;corner_reacquire<=0;corner_votes<=0;end
       else corner_reacquire<=corner_reacquire+1'b1;
      end else begin corner_reacquire<=0;if(corner_phase==3)corner_phase<=2;end
     end else if(!corner_locked && have_full && (corner_evidence==1 || corner_evidence==-1))begin
      // Capture the incoming stem on the first spatially connected side bar.
      // At speed that bar may cross a sample row in one camera frame. This
      // only starts stem-following: the same side must later reach the near
      // row before timed axle travel/pivot, and two clear frames cancel it.
      last_corner_right<=corner_evidence==1;
      corner_active<=1;corner_right<=corner_evidence==1;corner_age<=0;corner_phase<=0;corner_phase_age<=0;
      corner_trim<=0;corner_capture_age<=0;
      corner_settle_seen<=0;
      corner_stem<=debug_centroids[2*XW+:XW];corner_stem_width<=debug_counts[2*CW+:CW];
      corner_left_old<=!shape_full;corner_reacquire<=0;corner_votes<=0;corner_clear<=0;
     end else corner_votes<=0;
    end
   end
   // Hard conditions never borrow the remembered turn direction.
   // A clipped diagonal can appear two-sided for one frame as it crosses
   // a scan row. Brake immediately, but preserve its earlier stem/direction;
   // persistent two-frame ambiguity cancels it. Hard faults remain immediate.
   if(!corner_safe || (debug_feature_valid && corner_blocked &&
      (!corner_active || corner_ambiguous_frames>=1)))begin
    if(corner_active)corner_locked<=1;
    corner_active<=0;corner_votes<=0;corner_reacquire<=0;corner_recover<=0;
    corner_trim<=0;corner_capture_age<=0;
    corner_settle_seen<=0;
   end
   if(corner_active && (corner_age>=CAW'(CORNER_TIMEOUT_CYCLES) || (corner_phase>=2 && corner_phase_age>=CAW'(CORNER_PIVOT_MAX_CYCLES))))begin
    corner_active<=0;corner_locked<=1;corner_votes<=0;corner_recover<=0;
    corner_trim<=0;corner_capture_age<=0;
    corner_settle_seen<=0;
   end
   // The card controller owns this junction. Forget any automatic corner here.
   if(card_driving)begin corner_active<=0;corner_locked<=0;corner_votes<=0;corner_phase<=0;
    corner_trim<=0;corner_capture_age<=0;corner_reacquire<=0;corner_settle_seen<=0;end
  end
 end
 wire near_wide=debug_row_valid==3'b011 && debug_counts[2*CW+:CW]>CW'(W/2) &&
                debug_counts[2*CW+:CW]<=CW'(5*W/8);
`ifndef VERILATOR
 // Read-only ordinary-corner diagnostics: distinguish a guided RECOVER from
 // the ordinary follower's display4 without changing control or motor state.
 wire unused_corner_source;
 snapshot_probes #(.ID("CRNR"),.SW(1),.PW(32)) corner_debug(.clk,
  .probe({debug_frame_id[7:0],search_hold,corner_sequence_bad,corner_reacquire,
   debug_frame_good,card_driving,stopped,inhibited,corner_early_capture,corner_turn_line,
   debug_junction,debug_row_valid,corner_safe,corner_left_old,corner_trim,corner_phase,
   corner_right,corner_locked,corner_active}),.source(unused_corner_source));
`endif
 wire mid_wide=debug_row_valid==3'b101 && debug_counts[CW+:CW]>CW'(W/2) &&
               debug_counts[CW+:CW]<=CW'(5*W/8);
 wire [XW-1:0] clear_centre=near_wide ? debug_centroids[XW+:XW]:debug_centroids[2*XW+:XW];
 wire signed [31:0] row_gap=int'(clear_centre)-int'(debug_centroids[0+:XW]);
 always_comb begin
  control_valid=debug_row_valid;control_basic=basic_error;control_advanced=advanced_error;control_heading=heading;
  fallback_target=(3*int'(debug_centroids[XW+:XW])-int'(debug_centroids[2*XW+:XW]))/2;
  if(fallback_target<0)fallback_target=0;
  if(fallback_target>W-1)fallback_target=W-1;
  en=0;em=0;ef=0;shape_error=0;
  follow_target=W/2;
  // V11 dedicated follow mode: look between near and middle, with explicit
  // single-row fallback. Only steer using clear rows.
  if(FOLLOW_PROFILE!=0 && bypass)begin
   control_valid[2]=0;
   if(!(debug_junction[2] || debug_junction[1]))begin
    if(debug_row_valid[2:1]==2'b11)begin
     follow_target=(int'(debug_centroids[2*XW+:XW])+int'(debug_centroids[XW+:XW]))/2;
     control_valid[2]=1;
    end else if(debug_row_valid[2])begin follow_target=int'(debug_centroids[2*XW+:XW]);control_valid[2]=1;end
    else if(debug_row_valid[1])begin follow_target=int'(debug_centroids[XW+:XW]);control_valid[2]=1;end
   end else if((near_wide || mid_wide) && row_gap<W/6 && row_gap> -(W/6))begin
    // A tape seam can widen one row. Use the other two if they agree.
    follow_target=(int'(clear_centre)+int'(debug_centroids[0+:XW]))/2;
    control_valid[2]=1;
   end
   // A centred stripe can round to either middle pixel.
   if(follow_target==W/2-1 || follow_target==W/2)control_basic=16'sd0;
   else control_basic=16'(follow_target-W/2);
  end
  if(FOLLOW_PROFILE==2 && bypass)begin
   // Require forward evidence in the middle row plus either neighbour.
   // No wide-seam heuristic or blind continuation on near-row evidence alone.
   control_valid[2]=debug_row_valid[1] && (debug_row_valid[2] || debug_row_valid[0]);
   if(debug_row_valid[2] && debug_row_valid[1])follow_target=(int'(debug_centroids[2*XW+:XW])+int'(debug_centroids[XW+:XW]))/2;
   else if(debug_row_valid[1] && debug_row_valid[0])follow_target=(int'(debug_centroids[XW+:XW])+int'(debug_centroids[0+:XW]))/2;
   else follow_target=W/2;
   control_basic=(follow_target==W/2-1 || follow_target==W/2) ? 16'sd0:16'(follow_target-W/2);
  end
  if(FOLLOW_PROFILE>=3)begin
   // Approximate perspective normalization for 75mm height / 45deg pitch.
   en=(int'(debug_centroids[2*XW+:XW])-W/2)*7/8;
   em=int'(debug_centroids[XW+:XW])-W/2;
   ef=(int'(debug_centroids[0+:XW])-W/2)*5/4;
   control_valid[2]=shape_full;
   // Offset + heading + bend preview: em + (ef-en)/2.
   if(&debug_row_valid)shape_error=em+(ef-en)*3/4;
   else if(debug_row_valid[2:1]==2'b11)shape_error=2*em-en;
   else if(debug_row_valid[1:0]==2'b11)shape_error=(em+ef)/2;
   else begin
    if(debug_row_valid[1])shape_error=em;
    else if(debug_row_valid[2])shape_error=en;
    else if(debug_row_valid[0])shape_error=ef;
    // Visible edge-only recovery for up to 15 frames after good tracking.
    // A centred near-only stump at the end of a line must stop.
    control_valid[2]=have_full && partial_age<15 && (|debug_row_valid) &&
                     !(|debug_junction) && (shape_error>W/5 || shape_error< -(W/5));
   end
   if(FOLLOW_PROFILE>=4 && shape_full)shape_error=align_error;
   if(shape_error>W/2)shape_error=W/2;
   if(shape_error< -(W/2))shape_error= -(W/2);
   if(shape_error>=-2 && shape_error<=2)shape_error=0;
   control_basic=16'(shape_error);
  end
  if(FOLLOW_PROFILE==6)begin
   control_valid[2]=track_pair || track_single_ok;
   control_basic=track_single_ok && !track_pair ? 16'(track_single) : 16'(track_error);
   if(control_basic>=-16'sd2 && control_basic<=16'sd2)control_basic=0;
   if(corner_evidence!=0 && (shape_full || corner_votes!=0))control_valid[2]=1;
   if(corner_active && corner_safe)control_valid[2]=(corner_phase!=0 || debug_row_valid[2] || corner_near_bar);
   if(corner_locked || !corner_safe || corner_blocked)control_valid[2]=0;
  end
  // R9: bypass (SW0) is the plain Pass loop, so no row fallback there.
  // V4's basic-mode middle-row fallback was removed for that reason.
  if(ROW_FALLBACK!=0 && !bypass && FOLLOW_PROFILE<3)begin
   // Advanced: near+middle can supply a linear lookahead when only the far
   // row is absent, never when it is ambiguous.
   if(debug_row_valid[2:1]==2'b11 && !debug_row_valid[0] && !debug_junction[0])begin
    control_valid[0]=1;control_advanced=16'(fallback_target-W/2);
    control_heading=16'(2*(int'(debug_centroids[XW+:XW])-int'(debug_centroids[2*XW+:XW])));
   end
  end
 end
 logic obstacle,sensor_fault,nav_inhibit;
 reset_sync control_reset(.clk,.arst,.reset);
 reset_sync camera_reset(.clk(cam_clk),.arst,.reset(cam_reset));
 // SW0 bypass also switches the detector to the plain path (R9).
 (* altera_attribute="-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS", preserve *) logic [1:0] bypass_cam_sync;
 always_ff @(posedge cam_clk or posedge cam_reset)
  if(cam_reset) bypass_cam_sync<=0; else bypass_cam_sync<={bypass_cam_sync[0],bypass};
 logic [23:0] snap_used_threshold,snap_next_threshold,snap_mean,snap_peak,snap_max_edge;
 logic [2:0] snap_used_ready,snap_next_ready;
 logic [7:0] snap_frame_threshold;
 logic snap_robust,snap_dark;
 logic [31:0] snap_row_word[3],snap_stat_word[3];
 always_comb
  for(integer r=0;r<3;r=r+1) begin
   snap_row_word[r]={9'(centroids[r*XW+:XW]),9'(counts[r*CW+:CW]),snap_used_threshold[r*8+:8],6'b0};
   snap_stat_word[r]={snap_mean[r*8+:8],snap_peak[r*8+:8],snap_max_edge[r*8+:8],snap_next_threshold[r*8+:8]};
  end
 assign snap_results={frame_id,snap_frame_threshold,5'b0,snap_robust,snap_dark,frame_good,
                      20'b0,snap_used_ready,snap_next_ready,junction,row_valid,
                      snap_row_word[0],snap_row_word[1],snap_row_word[2],
                      snap_stat_word[0],snap_stat_word[1],snap_stat_word[2]};
 line_detector #(.W(W),.H(H),.ROBUST(ROBUST_LINE),.EDGE_CENTER(FOLLOW_PROFILE>=2 ? 1:0),.DOMINANT_RUN(FOLLOW_PROFILE==6 ? 1:0)) detector(
  .clk(cam_clk),.reset(cam_reset),.pixel_valid,.sof,.eof,.frame_abort,.gray,.threshold,.dark_line,
  .robust_en(FOLLOW_PROFILE!=0 || !bypass_cam_sync[1]),.x,.y,
  .feature_valid,.frame_good,.row_valid,.junction,.centroids,.counts,.frame_id,.left_edges,.right_edges,.clipped,
  .snap_used_threshold,.snap_next_threshold,.snap_mean,.snap_peak,.snap_max_edge,
  .snap_used_ready,.snap_next_ready,.snap_frame_threshold,.snap_robust,.snap_dark);
 always_ff @(posedge cam_clk or posedge cam_reset)
  if(cam_reset) cam_overrun<=0;
  else if(feature_valid && busy) cam_overrun<=1;
 always_ff @(posedge clk or posedge reset)
  if(reset) overrun_sync<=0; else overrun_sync<={overrun_sync[0],cam_overrun};
 assign cdc_fault=overrun_sync[1];
 cdc_mailbox #(.WIDTH(FW)) features_crossing(
  .src_clk(cam_clk),.src_reset(cam_reset),.src_valid(feature_valid),
  .src_data({left_edges,right_edges,clipped,frame_id,counts,centroids,junction,row_valid,frame_good}),.src_busy(busy),
  .dst_clk(clk),.dst_reset(reset),.dst_accept(1'b1),.dst_data(payload),.dst_valid(debug_feature_valid));
 assign {debug_left_edges,debug_right_edges,debug_clipped,debug_frame_id,debug_counts,debug_centroids,debug_junction,debug_row_valid,debug_frame_good}=payload;
 safety_stop safety(.clk,.reset,.stop_event,.release_event,.stopped);
 curve_fit #(.W(W)) fit(.centroids(debug_centroids),.basic_error,.advanced_error,.heading,.curvature);
 distance_guard #(.TIMEOUT_CYCLES(DISTANCE_TIMEOUT)) range_guard(
  .clk,.reset,.sample(distance_sample),.valid(distance_valid),.distance_mm,.blocked(obstacle),.fault(sensor_fault));
 navigation_fsm #(.FRAME_TIMEOUT(FRAME_TIMEOUT),.RECOVER_FRAMES(RECOVER_FRAMES),.BASE_SPEED(BASE_SPEED),
  .HOLD_FRAMES(HOLD_FRAMES),.HOLD_CYCLES(HOLD_CYCLES)) navigation(
  .clk,.reset,.stopped,.stop_event,.bypass(FOLLOW_PROFILE>=3 ? 1'b1:bypass),.feature_valid(debug_feature_valid),
  .frame_good(debug_frame_good && !cdc_fault && (FOLLOW_PROFILE!=6 || !corner_sequence_bad) && (bypass || FOLLOW_PROFILE>=3 || !(|debug_junction))),.row_valid(control_valid),
  .basic_error(control_basic),.advanced_error(control_advanced),.heading(control_heading),.sensor_required,.sensor_fault,.obstacle,
  .inhibit(nav_inhibit),.steering,.speed,.state(nav_state));
 assign inhibited=arst || reset || cdc_fault || (FOLLOW_PROFILE==6 ?
  (!corner_safe || ((corner_locked || corner_blocked || search_hold ||
   (nav_inhibit && !(corner_active && corner_phase!=0))) && !recovery_search)) : nav_inhibit);
 wire signed [15:0] legacy_left,legacy_right;
 motion_control motor_mixer(.inhibit(inhibited),.steering,.speed,.left(legacy_left),.right(legacy_right));
 integer follow_abs,follow_speed,follow_delta;
 always_comb begin
  follow_abs=steering<0 ? (0-int'(steering)):int'(steering);
  // Lower straight speed (about 75 mm/s nominal) for a low-mounted camera.
  // Large errors slow the centre speed; wheel correction never reverses.
  follow_speed=(FOLLOW_PROFILE==2 ? 120:96)-follow_abs/2;
  if(follow_speed<64)follow_speed=64;
  if(FOLLOW_PROFILE==2 && (|debug_clipped))follow_speed=64;
  follow_delta=int'(steering)*2;
  if(follow_delta>follow_speed)follow_delta=follow_speed;
  if(follow_delta< -follow_speed)follow_delta=-follow_speed;
  motor_left=legacy_left;motor_right=legacy_right;
  if(FOLLOW_PROFILE>=3)begin
   follow_speed=120-follow_abs;
   if(follow_speed<32)follow_speed=32;
   if(!shape_full || (|debug_clipped))follow_speed=32;
   follow_delta=int'(steering)*4;
   if(follow_delta>160)follow_delta=160;
   if(follow_delta< -160)follow_delta=-160;
   if(pivot_active)begin
    follow_speed=0;
    follow_delta=steering<0 ? -180:180;
   end
  end
  if(FOLLOW_PROFILE>=4)begin
   // Forward motion is allowed only after gross heading correction.
   // Near-centred and near-vertical: cruise; otherwise converge slowly.
   follow_speed=(align_offset>=-12 && align_offset<=12 && align_heading>=-8 && align_heading<=8) ? 100:80;
   if(FOLLOW_PROFILE==5)follow_speed=(align_heading>=-8 && align_heading<=8 && align_offset>=-80 && align_offset<=80) ? 80:48;
   follow_delta=int'(steering)*2;
   if(follow_delta>120)follow_delta=120;
   if(follow_delta< -120)follow_delta=-120;

   if(pivot_active || !shape_full || align_error>70 || align_error< -70 || align_heading>(FOLLOW_PROFILE==5 ? 24:35) || align_heading< -(FOLLOW_PROFILE==5 ? 24:35))begin
    follow_speed=0;
    follow_delta=(align_heading>(FOLLOW_PROFILE==5 ? 24:35) || align_heading< -(FOLLOW_PROFILE==5 ? 24:35)) ? (align_heading<0 ? -180:180):
     (steering==0 ? 0:(steering<0 ? -180:180));
   end
  end
  if(FOLLOW_PROFILE==6)begin
   follow_speed=80;
   if(follow_abs>24 || !debug_row_valid[2] || (|debug_clipped))follow_speed=56;
   if(track_single_ok)follow_speed=44;
   follow_delta=int'(steering)*5/2;
   if(follow_delta>follow_speed)follow_delta=follow_speed;
   if(follow_delta< -follow_speed)follow_delta=-follow_speed;
   // V35: ordinary tracking uses forward arcs. A distant angled row
   // cannot authorize a pivot; the corner FSM waits for the near bar.
   // Follow the incoming stem even on the first sighting of a corner.
   if(corner_active || (have_full && (corner_evidence==1 || corner_evidence== -1)))begin
    follow_speed=(corner_active && corner_phase==1) ? 44:80;follow_delta=0;
    if((!corner_active || corner_phase==0) && debug_row_valid[2])begin
     follow_delta=(int'(debug_centroids[2*XW+:XW])-W/2)*2;
     if(follow_delta>40)follow_delta=40;
     if(follow_delta< -40)follow_delta=-40;
    end
    if(corner_active && corner_phase==2)begin
     follow_speed=0;follow_delta=(SETTLED_CORNER!=0 && corner_trim ? corner_trim_right:corner_right) ? 180:-180;
     if(corner_capture_now)follow_delta=0;
    end
    if(corner_active && corner_phase==3)begin follow_speed=0;follow_delta=0;end
   end
  end
  if(FOLLOW_PROFILE!=0 && (bypass || FOLLOW_PROFILE>=3))begin
   if(recovery_search)begin follow_speed=0;follow_delta=search_right ? 180:-180;end
   motor_left=inhibited ? 16'sd0:16'(follow_speed+follow_delta);
   motor_right=inhibited ? 16'sd0:16'(follow_speed-follow_delta);
  end
 end
endmodule

