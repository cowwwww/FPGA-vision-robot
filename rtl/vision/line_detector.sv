// Find the line centre on three image rows. Gaps between valid pixels are allowed.
// SOF marks the first pixel and EOF marks the last pixel of a frame.
// Sample rows at H/4, 2*(H/4) and 3*(H/4), from farthest to nearest.
// Pixels must arrive in row order. Mark the results invalid if the frame is bad.
// Save the threshold and dark/bright setting at SOF and use them for the whole frame.
module line_detector #(
 parameter integer EDGE_CENTER=0,DOMINANT_RUN=0,W=320,H=240,MIN_PIXELS=2,MAX_PIXELS=W/2,
 parameter integer ROBUST=0,MIN_RUN=4,MAX_GAP=2,MIN_CONTRAST=12,MIN_EDGE=2,
 // Plain bright-line threshold used when robust detection is switched off
 // and the threshold input selects automatic (0).
 parameter integer BYPASS_THRESHOLD=208,
 parameter integer XW=$clog2(W),YW=$clog2(H),SW=$clog2(W*W),CW=$clog2(W+1)
)(
 input logic clk,reset,pixel_valid,sof,eof,frame_abort,
 input logic [7:0] gray,threshold,
 input logic dark_line,
 // R9 bypass: 0 forces the plain threshold/run detector. Latched at SOF.
 input logic robust_en,
 input logic [XW-1:0] x,
 input logic [YW-1:0] y,
 output logic feature_valid,frame_good,
 output logic [2:0] row_valid,junction,
 output logic [3*XW-1:0] centroids,
 output logic [3*CW-1:0] counts,
 output logic [15:0] frame_id,
 output logic [3*XW-1:0] left_edges,right_edges,
 output logic [2:0] clipped,
 // Frame-grab / golden-model state, rows packed far=[7:0], mid=[15:8], near=[23:16].
 // Valid from the frame's result until the next SOF (frame_snap copies them at
 // the next frame's first pixel). used_* = adaptive state this frame was judged
 // with (latched at SOF); next_* = state computed from this frame.
 output logic [23:0] snap_used_threshold,snap_next_threshold,snap_mean,snap_peak,snap_max_edge,
 output logic [2:0] snap_used_ready,snap_next_ready,
 output logic [7:0] snap_frame_threshold,
 output logic snap_robust,snap_dark
);
 // ROBUST is enabled only by the physical board. A bright threshold of zero
 // selects per-row adaptation from the previous complete frame; other values
 // are manual thresholds. Dark-line legacy operation remains available.
 logic [7:0] auto_threshold[3],peak[3],max_edge[3];
 logic [23:0] intensity_sum[3];
 // Row mean over the centred power-of-two window, so the mean is a shift.
 // V4 divided the full-row sum by W=320 at EOF: three combinational
 // dividers in the PCLK domain and a -11.457 ns setup slack.
 localparam integer MEAN_LOG2=$clog2(W+1)-1,MEAN_X0=(W-(1<<MEAN_LOG2))/2;
 wire in_mean_window=int'(x)>=MEAN_X0 && int'(x)<MEAN_X0+(1<<MEAN_LOG2);
 logic [7:0] row_mean[3];
 logic [2:0] contrast_ok;
 logic [7:0] used_threshold[3];
 logic [2:0] used_ready;
 always_comb begin
  for(integer r=0;r<3;r=r+1) begin
   snap_used_threshold[r*8+:8]=used_threshold[r];snap_next_threshold[r*8+:8]=auto_threshold[r];
   snap_mean[r*8+:8]=row_mean[r];snap_peak[r*8+:8]=peak[r];snap_max_edge[r*8+:8]=max_edge[r];
  end
  snap_used_ready=used_ready;snap_next_ready=auto_ready;
  snap_frame_threshold=frame_threshold;snap_robust=frame_robust;snap_dark=polarity;
 end
 always_comb
  for(integer r=0;r<3;r=r+1) begin
   row_mean[r]=8'(intensity_sum[r]>>MEAN_LOG2);
   contrast_ok[r]=int'(peak[r])-int'(row_mean[r])>=MIN_CONTRAST && max_edge[r]>=8'(MIN_EDGE);
  end
 logic [7:0] gray_prev,gray_prev2;
 wire [7:0] pair_min=gray<gray_prev ? gray:gray_prev;
 wire [7:0] plateau=pair_min<gray_prev2 ? pair_min:gray_prev2;
 logic [2:0] auto_ready;
 logic [CW-1:0] run_hits[3],gap[3];
 logic [SW-1:0] run_sum[3];
 wire edge_valid;
 wire [7:0] edge_value;
 wire [XW-1:0] edge_x;
 wire [YW-1:0] edge_y;
 // Lesson 5 hdiff compares each pixel with its left neighbour.
 // Its result arrives one clock later. We use it to check line contrast.
 hdiff #(.W(W),.H(H)) lesson5_edges(
  .clk,.reset(reset || frame_abort),.in_valid(pixel_valid && ordered && !frame_abort),
  .in_pixel(gray),.in_x(x),.in_y(y),.out_valid(edge_valid),
  .out_val(edge_value),.out_x(edge_x),.out_y(edge_y));
 logic active,bad,have_end,polarity,frame_robust;
 logic [7:0] frame_threshold;
 wire automatic_white=frame_robust && !polarity && frame_threshold==0;
 wire [7:0] plain_threshold=(!frame_robust && !polarity && frame_threshold==0) ?
                            8'(BYPASS_THRESHOLD) : frame_threshold;
 // Close only significant runs. One/two dark pixels within a line are tolerated;
 // separate significant runs remain ambiguous and inhibit navigation.
 integer nh,ng,ns;
 logic sample_match;
 logic [XW-1:0] run_first[3],run_last[3],row_first[3],row_last[3];
 logic [CW-1:0] remembered_width[3];
 logic [CW-1:0] best_hits[3],second_hits[3];
 logic [XW-1:0] best_first[3],best_last[3];
 integer chosen_hits,chosen_runs,chosen_first,chosen_last;
 logic [5:0] width_age[3];
 logic [3*XW-1:0] pending_left,pending_right,pending_centres;
 logic [2:0] pending_clipped;
 integer edge_width,edge_centre;
 logic one_clipped,both_clipped,edge_ok;


 logic [XW-1:0] expect_x;
 logic [YW-1:0] expect_y;
 logic [SW-1:0] sums[3];
 logic [CW-1:0] hits[3],runs[3];
 logic previous_dark[3];
 logic [2:0] div_busy,div_done,div_zero;
 logic [SW-1:0] quotients[3];
 logic [2:0] pending_valid,pending_junction;
 logic [3*CW-1:0] pending_counts;
 logic pending_good;
 logic [15:0] sequence_id;
 wire first_ok=sof && x==0 && y==0;
 wire ordered=(sof ? first_ok : active && x==expect_x && y==expect_y);
 wire last_ok=eof && x==XW'(W-1) && y==YW'(H-1);
 wire match_pixel=polarity ? gray<frame_threshold : gray>plain_threshold;
 wire close_frame=pixel_valid && eof;
 wire start_div=close_frame && !(|div_busy) && !have_end;
 genvar r;
 generate for(r=0;r<3;r=r+1) begin: divisions
  unsigned_divider #(.WIDTH(SW)) div(
   .clk,.reset,.start(start_div),.numerator(sums[r]),
   .denominator(SW'(hits[r])),.busy(div_busy[r]),.done(div_done[r]),
   .divide_by_zero(div_zero[r]),.quotient(quotients[r]));
 end endgenerate
 always_ff @(posedge clk) begin
  feature_valid<=0;
  if(reset) begin
   active<=0;bad<=0;have_end<=0;polarity<=1;frame_threshold<=96;frame_robust<=ROBUST!=0;
   used_ready<=0;for(integer r=0;r<3;r=r+1) used_threshold[r]<=208;
   gray_prev<=0;gray_prev2<=0;auto_ready<=0;
   for(integer r=0;r<3;r=r+1) begin
    auto_threshold[r]<=208;peak[r]<=0;max_edge[r]<=0;intensity_sum[r]<=0;
    run_hits[r]<=0;gap[r]<=0;run_sum[r]<=0;
   end
   left_edges<=0;right_edges<=0;clipped<=0;pending_left<=0;pending_right<=0;pending_centres<=0;pending_clipped<=0;
   for(integer r=0;r<3;r=r+1)begin run_first[r]<=0;run_last[r]<=0;row_first[r]<=0;row_last[r]<=0;remembered_width[r]<=0;width_age[r]<=63;best_hits[r]<=0;second_hits[r]<=0;best_first[r]<=0;best_last[r]<=0;end
   expect_x<=0;expect_y<=0;pending_good<=0;pending_valid<=0;
   pending_junction<=0;pending_counts<=0;sequence_id<=0;frame_id<=0;
   frame_good<=0;row_valid<=0;junction<=0;centroids<=0;counts<=0;
   for(integer r=0;r<3;r=r+1) begin sums[r]<=0;hits[r]<=0;runs[r]<=0;previous_dark[r]<=0;end
  end else if(frame_abort) begin
   // Send an invalid result now, even if the previous division is still running.
   // Let that division finish. Clearing have_end stops its old result being sent.
   active<=0;bad<=1;have_end<=0;feature_valid<=1;frame_good<=0;
   gray_prev<=0;gray_prev2<=0;auto_ready<=0;
   for(integer r=0;r<3;r=r+1) begin
    auto_threshold[r]<=208;peak[r]<=0;max_edge[r]<=0;intensity_sum[r]<=0;
    run_hits[r]<=0;gap[r]<=0;run_sum[r]<=0;
   end
   row_valid<=0;junction<=0;centroids<=0;counts<=0;clipped<=0;
   for(integer r=0;r<3;r=r+1)begin remembered_width[r]<=0;width_age[r]<=63;best_hits[r]<=0;second_hits[r]<=0;end
   sequence_id<=sequence_id+1'b1;frame_id<=sequence_id+1'b1;
   for(integer r=0;r<3;r=r+1) begin sums[r]<=0;hits[r]<=0;runs[r]<=0;previous_dark[r]<=0;end
  end else begin
   if(edge_valid) begin
    for(integer r=0;r<3;r=r+1)
     if(edge_y==YW'((r+1)*(H/4)) && edge_x!=0 && edge_value>max_edge[r])
      max_edge[r]<=edge_value;
   end
   if(pixel_valid) begin
    if(ordered)begin gray_prev<=gray;gray_prev2<=gray_prev;end
    if(sof) begin
     active<=1; bad<=!first_ok; polarity<=dark_line;frame_threshold<=threshold;
     frame_robust<=ROBUST!=0 && robust_en;
     used_ready<=auto_ready;for(integer r=0;r<3;r=r+1) used_threshold[r]<=auto_threshold[r];
     for(integer r=0;r<3;r=r+1) begin
      peak[r]<=0;max_edge[r]<=0;intensity_sum[r]<=0;
      run_hits[r]<=0;gap[r]<=0;run_sum[r]<=0;
     end
     for(integer r=0;r<3;r=r+1) begin sums[r]<=0;hits[r]<=0;runs[r]<=0;previous_dark[r]<=0;best_hits[r]<=0;second_hits[r]<=0;end
    end else if(!ordered) bad<=1;
    if(x==XW'(W-1)) begin expect_x<=0;expect_y<=y+1'b1;end
    else begin expect_x<=x+1'b1;expect_y<=y;end
    if(active && !sof && ordered) begin
     for(integer r=0;r<3;r=r+1) begin
      if(y==YW'((r+1)*(H/4))) begin
       if(in_mean_window)intensity_sum[r]<=intensity_sum[r]+24'(gray);
       // A three-pixel bright plateau prevents a lone glint from setting the
       // automatic threshold above the real line. x>=2 excludes row boundaries.
       if(x>=2 && plateau>peak[r])peak[r]<=plateau;
       if(!frame_robust) begin
        if(match_pixel) begin
         sums[r]<=sums[r]+SW'(x);hits[r]<=hits[r]+1'b1;
         if(!previous_dark[r]) runs[r]<=runs[r]+1'b1;
        end
        previous_dark[r]<=match_pixel;
       end else begin
        sample_match=automatic_white ? gray>auto_threshold[r]:match_pixel;
        nh=int'(run_hits[r]);ns=int'(run_sum[r]);ng=int'(gap[r]);
        if(sample_match) begin if(nh==0)run_first[r]<=x;run_last[r]<=x;nh=nh+1;ns=ns+int'(x);ng=0;end
        else if(nh!=0)ng=ng+1;
        if(ng>MAX_GAP || x==XW'(W-1)) begin
         if(nh>=MIN_RUN) begin
          if(nh>int'(best_hits[r]))begin
           second_hits[r]<=best_hits[r];best_hits[r]<=CW'(nh);
           best_first[r]<=run_first[r];best_last[r]<=sample_match ? x:run_last[r];
          end else if(nh>int'(second_hits[r]))second_hits[r]<=CW'(nh);
          row_first[r]<=run_first[r];row_last[r]<=sample_match ? x:run_last[r];
          hits[r]<=hits[r]+CW'(nh);sums[r]<=sums[r]+SW'(ns);runs[r]<=runs[r]+1'b1;
         end
         nh=0;ns=0;ng=0;
        end
        run_hits[r]<=CW'(nh);run_sum[r]<=SW'(ns);gap[r]<=CW'(ng);
       end
      end
     end
    end
    if(eof) begin
     active<=0;
     if(start_div) begin
      have_end<=1;
      pending_good<=active && !bad && ordered && last_ok && !sof;
      sequence_id<=sequence_id+1'b1;
      for(integer r=0;r<3;r=r+1) begin
       chosen_hits=int'(hits[r]);chosen_runs=int'(runs[r]);
       chosen_first=int'(row_first[r]);chosen_last=int'(row_last[r]);
       // A clear tape stripe outweighs tiny floor glints. Comparable branches
       // remain ambiguous; only edge-centre mode uses this selected run.
       if(DOMINANT_RUN!=0 && EDGE_CENTER!=0 && frame_robust &&
          best_hits[r]>=CW'(12) && second_hits[r]<=(best_hits[r]>>2))begin
        chosen_hits=int'(best_hits[r]);chosen_runs=1;
        chosen_first=int'(best_first[r]);chosen_last=int'(best_last[r]);
       end
       // Mean-to-peak midpoint separates a narrow bright stripe from the floor.
       // Reject flat/washed-out scenes instead of treating them as a usable line.
       auto_threshold[r]<=8'((int'(row_mean[r])+int'(peak[r]))>>1);
       auto_ready[r]<=active && !bad && ordered && last_ok && !sof && contrast_ok[r];
       pending_valid[r]<=(!automatic_white || (auto_ready[r] && contrast_ok[r])) &&
                         chosen_hits>=MIN_PIXELS && chosen_hits<=MAX_PIXELS && chosen_runs==1;
       pending_junction[r]<=chosen_runs>1 || chosen_hits>MAX_PIXELS;
       pending_counts[r*CW+:CW]<=CW'(chosen_hits);
       pending_left[r*XW+:XW]<=XW'(chosen_first);pending_right[r*XW+:XW]<=XW'(chosen_last);
       pending_clipped[r]<=0;
       if(EDGE_CENTER!=0)begin
        edge_width=chosen_last-chosen_first+1;
        edge_centre=(chosen_first+chosen_last)/2;
        one_clipped=(chosen_first==0) ^ (chosen_last==W-1);
        both_clipped=(chosen_first==0) && (chosen_last==W-1);
        edge_ok=frame_robust && chosen_runs==1 && chosen_hits>=MIN_RUN &&
                chosen_hits<=MAX_PIXELS && !both_clipped &&
                (!automatic_white || (auto_ready[r] && contrast_ok[r]));
        if(width_age[r]<63)width_age[r]<=width_age[r]+1'b1;
        if(one_clipped)begin
         // Recover only a recently measured stripe, never invent width at startup.
         edge_ok=edge_ok && remembered_width[r]>=CW'(MIN_RUN) && width_age[r]<25;
         if(chosen_first==0)edge_centre=chosen_last-int'(remembered_width[r])/2;
         else edge_centre=chosen_first+int'(remembered_width[r])/2;
         pending_clipped[r]<=edge_ok;
        end else if(edge_ok && active && !bad && ordered && last_ok)begin
         remembered_width[r]<=CW'(edge_width);width_age[r]<=0;
        end
        if(edge_centre<0)edge_centre=0;
        if(edge_centre>=W)edge_centre=W-1;
        pending_centres[r*XW+:XW]<=XW'(edge_centre);
        pending_valid[r]<=edge_ok;
       end

      end
     end else bad<=1;
    end else if(x==XW'(W-1) && y==YW'(H-1)) begin bad<=1;active<=0;end
   end
   if(have_end && (&div_done)) begin
    feature_valid<=1;frame_good<=pending_good;row_valid<=pending_good ? pending_valid : 3'b0;
    junction<=pending_good ? pending_junction : 3'b0;counts<=pending_counts;
    frame_id<=sequence_id;have_end<=0;left_edges<=pending_left;right_edges<=pending_right;clipped<=pending_good ? pending_clipped:3'b0;
    for(integer r=0;r<3;r=r+1) centroids[r*XW+:XW]<=EDGE_CENTER!=0 ? pending_centres[r*XW+:XW]:quotients[r][XW-1:0];
   end
  end
 end
endmodule
