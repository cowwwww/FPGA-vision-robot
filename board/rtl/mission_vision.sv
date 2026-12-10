// Red target and branch candidates from one complete camera frame.
module mission_vision #(parameter integer TILED_STOP=0,BRANCH_GEOMETRY=0,STOP_BOTTOM=0)(
 input logic clk,reset,pixel_valid,sof,eof,frame_abort,
 input logic geometry_reset,
 input logic [7:0] gray,input logic [15:0] rgb565,
 input logic [8:0] x,input logic [7:0] y,input logic [23:0] thresholds,
 output logic result_valid,good,red_target,junction_near,
 output logic [2:0] branches,
 output logic [127:0] branch_geometry
);
 // RGB here is canonical command encoding. On V31, f800 means STOP
 // from physical green. Local tile evidence tolerates hue gaps and isolated
 // outliers in a real card without stretching one global bounding box.
 // Only the STOP plane is presented, so directional cards cannot suppress it.
 logic bbox_stop;
 generate if(TILED_STOP!=0)begin : stop_tiles
  wire [2:0] stop_card;
  direction_card #(.WIDE_ROI(1),.WIDE_Y0(STOP_BOTTOM!=0 ? 208:20),.WIDE_Y1(STOP_BOTTOM!=0 ? 240:220)) stop_region(.clk,.reset,.pixel_valid,.sof,.eof,.frame_abort,
   .x,.y,.rgb565(rgb565==16'hf800 ? 16'h001f:16'h0000),.card(stop_card));
  assign red_target=stop_card[0];
 end else begin : stop_legacy
  assign red_target=bbox_stop;
 end endgenerate
 localparam integer SCAN_ROWS=32;
 function automatic integer scan_y(input integer r);
  scan_y=r==0 ? 60:r==1 ? 120:r==2 ? 180:r==3 ? 220:r>=30 ? 8+(r-30)*8:24+(r-4)*8;
 endfunction
 wire scan=(y==60 || y==120 || y==180 || y==220 || (y>=8 && y<=224 && y[2:0]==0));
 logic active;
 logic [16:0] red_count;
 logic [8:0] red_min_x,red_max_x;
 logic [7:0] red_min_y,red_max_y;
 logic [8:0] hits[SCAN_ROWS][3],wide_hits[SCAN_ROWS][3],run_length;
 logic [2:0] solid[SCAN_ROWS];
 logic [8:0] wide_run,wide_run_start,longest[SCAN_ROWS],longest_start[SCAN_ROWS],longest_end[SCAN_ROWS];
 logic [8:0] second[SCAN_ROWS],second_start[SCAN_ROWS],second_end[SCAN_ROWS];
 integer coherent_wide[SCAN_ROWS][3],overlap_lo,overlap_hi;
 logic [7:0] row_min[SCAN_ROWS],row_max[SCAN_ROWS],row_threshold,wide_row_threshold,white_reference;
 logic [3:0] runs[SCAN_ROWS];
 logic [SCAN_ROWS-1:0] transverse;
 logic [SCAN_ROWS-1:0] side_support,transverse_q;
 logic [7:0] peak_q,floor_q;
 logic [8:0] first_bar_q;
 // A sloping Y need not contain a horizontal crossbar. Keep TWO connected
 // runs, then prove two arms -> one merge -> one incoming stem over five
 // adjacent rows. This cannot promote a lone L or disconnected speckles.
 function automatic integer regular_row(input integer n);
  integer yy;
  begin
   yy=8+8*n;
   regular_row=yy==8 ? 30:yy==16 ? 31:yy==120 ? 1:4+(yy-24)/8;
  end
 endfunction
 wire [8:0] fork_ls[28],fork_le[28],fork_rs[28],fork_re[28];
 wire [27:0] fork_pair;
 wire [23:0] fork_hit;
 logic [23:0] fork_q;
 // V32: a moving Y can skip the single merge-at-y208 position. Accept four
 // adjacent lower positions while retaining the same five connected rows.
 wire path_fork,path_near;
 wire [33:0] path_left,path_right;
 wire [8:0] path_stem;wire [7:0] path_merge;
 wire [251:0] path_lo0,path_hi0,path_len0,path_lo1,path_hi1,path_len1;
 fork_path45 connected_path(.clk,.reset,.pixel_valid,.sof,.eof,.frame_abort,.x,.y,.gray,
  .found(path_fork),.near_fork(path_near),.seed_left(path_left),.seed_right(path_right),
  .stem_x(path_stem),.merge_y(path_merge),.lo0(path_lo0),.hi0(path_hi0),.len0(path_len0),
  .lo1(path_lo1),.hi1(path_hi1),.len1(path_len1));
 wire fork_near_hit=(|fork_q[23:20]) || path_near;
 wire transverse_near_hit=transverse_q[3] || (|transverse_q[29:27]);
 wire junction_near_hit=transverse_near_hit || fork_near_hit;
`ifndef VERILATOR
 // EOF-latched real-board evidence; raw scan reductions are not stable frames.
 logic [5:0] junction_seq;
 logic [31:0] junction_probe;
 wire unused_junction_source;
 always_ff @(posedge clk)begin
  if(reset)begin junction_seq<=0;junction_probe<=0;end
  else if(!frame_abort && pixel_valid && active && eof)begin
   junction_seq<=junction_seq+1'b1;
   junction_probe<={junction_seq,transverse_near_hit,junction_near_hit,(fork_q | (path_fork ? 24'd1:24'd0))};
  end
 end
 snapshot_probes #(.ID("JUNC"),.SW(1),.PW(32)) junction_debug(.clk,
  .probe(junction_probe),.source(unused_junction_source));
`endif

 genvar fp;
 generate
  for(fp=0;fp<28;fp=fp+1)begin : fork_rows
   localparam integer R=regular_row(fp);
   wire first_is_left=longest_start[R]<second_start[R];
   assign fork_ls[fp]=first_is_left ? longest_start[R]:second_start[R];
   assign fork_le[fp]=first_is_left ? longest_end[R]:second_end[R];
   assign fork_rs[fp]=first_is_left ? second_start[R]:longest_start[R];
   assign fork_re[fp]=first_is_left ? second_end[R]:longest_end[R];
   assign fork_pair[fp]=second[R]>=8 && longest[R]<=160 &&
    int'(fork_rs[fp])>=int'(fork_le[fp])+8 &&
    int'(row_max[R])-int'(row_min[R])>=12;
  end
  for(fp=0;fp<24;fp=fp+1)begin : fork_connections
   localparam integer M=regular_row(fp+2),S=regular_row(fp+3),T=regular_row(fp+4);
   assign fork_hit[fp]=fork_pair[fp] && fork_pair[fp+1] &&
    // Each arm persists on adjacent rows; the empty gap closes downward.
    int'(fork_le[fp])>=int'(fork_ls[fp+1])+7 && int'(fork_le[fp+1])>=int'(fork_ls[fp])+7 &&
    int'(fork_re[fp])>=int'(fork_rs[fp+1])+7 && int'(fork_re[fp+1])>=int'(fork_rs[fp])+7 &&
    // Camera heading can put both connected arms on the same image slope.
    // A shallow split may close only 1-2 pixels per sampled row: require
    // non-widening separation toward the merge, preserving all connectivity.
    int'(fork_rs[fp])-int'(fork_le[fp])>=int'(fork_rs[fp+1])-int'(fork_le[fp+1]) &&
    // One following run must overlap BOTH arms, not merely lie between them.
    longest[M]>=24 && longest[M]<=240 && second[M]<8 &&
    int'(longest_end[M])>=int'(fork_ls[fp+1])+7 && int'(fork_le[fp+1])>=int'(longest_start[M])+7 &&
    int'(longest_end[M])>=int'(fork_rs[fp+1])+7 && int'(fork_re[fp+1])>=int'(longest_start[M])+7 &&
    // Two narrower connected rows below distinguish a Y from a U/isolated V.
    longest[S]>=8 && longest[S]<=80 && second[S]<8 &&
    longest[T]>=8 && longest[T]<=80 && second[T]<8 &&
    int'(longest[M])>=int'(longest[S])+16 &&
    int'(longest_end[M])>=int'(longest_start[S])+7 && int'(longest_end[S])>=int'(longest_start[M])+7 &&
    int'(longest_end[S])>=int'(longest_start[T])+7 && int'(longest_end[T])>=int'(longest_start[S])+7;
  end
 endgenerate
 // Reuse the current-frame intervals that proved this Y, not generic centres.
 wire [251:0] arm_lo0,arm_hi0,arm_len0,arm_lo1,arm_hi1,arm_len1;
 genvar ar;
 generate for(ar=0;ar<28;ar=ar+1)begin : arm_row_bus
  localparam integer A=regular_row(ar);
  assign arm_lo0[9*ar+:9]=longest_start[A];assign arm_hi0[9*ar+:9]=longest_end[A];assign arm_len0[9*ar+:9]=longest[A];
  assign arm_lo1[9*ar+:9]=second_start[A];assign arm_hi1[9*ar+:9]=second_end[A];assign arm_len1[9*ar+:9]=second[A];
 end endgenerate
 integer arm_seed_index,arm_seed_stem_row;
 logic [4:0] arm_seed_index_q;
 logic [33:0] arm_seed_left,arm_seed_right;
 logic [8:0] arm_seed_stem;
 logic [7:0] arm_seed_merge;
 logic [33:0] arm_seed_left_q,arm_seed_right_q;
 logic [8:0] arm_seed_stem_q;
 logic [7:0] arm_seed_merge_q;
 logic arm_seed_proof_q;
 always_comb begin
  arm_seed_index=int'(arm_seed_index_q);
  arm_seed_stem_row=regular_row(arm_seed_index+3);
  arm_seed_left={8'(16+8*arm_seed_index),9'((int'(fork_ls[arm_seed_index+1])+int'(fork_le[arm_seed_index+1]))/2),
   8'(8+8*arm_seed_index),9'((int'(fork_ls[arm_seed_index])+int'(fork_le[arm_seed_index]))/2)};
  arm_seed_right={8'(16+8*arm_seed_index),9'((int'(fork_rs[arm_seed_index+1])+int'(fork_re[arm_seed_index+1]))/2),
   8'(8+8*arm_seed_index),9'((int'(fork_rs[arm_seed_index])+int'(fork_re[arm_seed_index]))/2)};
  arm_seed_stem=9'((int'(longest_start[arm_seed_stem_row])+int'(longest_end[arm_seed_stem_row]))/2);
  arm_seed_merge=8'(24+8*arm_seed_index);
 end
 // Register priority selection separately from the row mux/centre arithmetic.
 // Payload is stable at x8; the helper's four-stage seed-distance pipelines
 // have completed before the unchanged x16 start in this same scan frame.
 always_ff @(posedge clk)begin
  if(reset)begin
   arm_seed_index_q<=0;arm_seed_left_q<=0;arm_seed_right_q<=0;
   arm_seed_stem_q<=160;arm_seed_merge_q<=0;arm_seed_proof_q<=0;
 end else if(active && pixel_valid && y==228)begin
   if(x==4)begin
    arm_seed_index_q<=0;
    for(integer a=0;a<24;a=a+1)if(fork_q[a])arm_seed_index_q<=5'(a);
   end
   if(x==8)begin
    arm_seed_left_q<=path_fork ? path_left:arm_seed_left;arm_seed_right_q<=path_fork ? path_right:arm_seed_right;
    arm_seed_stem_q<=path_fork ? path_stem:arm_seed_stem;arm_seed_merge_q<=path_fork ? path_merge:arm_seed_merge;
    arm_seed_proof_q<=path_fork || (|fork_q);
   end
  end
 end
 wire [127:0] arm_geometry;
 // Mission sequence is independent of KEY2's geometry-only restart. An old
 // queued mailbox frame must not make the restarted controller see backwards
 // frame IDs when the new arm tracker begins again.
 logic [15:0] arm_frame_id;
 always_ff @(posedge clk)
  if(reset)arm_frame_id<=0;
  else if(active && pixel_valid && eof)arm_frame_id<=arm_frame_id+1'b1;
 generate if(BRANCH_GEOMETRY!=0)begin : selected_geometry
  branch_arm_tracker arms(.clk,.reset(reset || geometry_reset),.abort_frame(frame_abort),
   .start(active && pixel_valid && y==228 && x==16),.lo0(path_lo0),.hi0(path_hi0),.len0(path_len0),
   .lo1(path_lo1),.hi1(path_hi1),.len1(path_len1),.proof(arm_seed_proof_q),.seed_left(arm_seed_left_q),.seed_right(arm_seed_right_q),
   .stem_x(arm_seed_stem_q),.merge_y(arm_seed_merge_q),.mid_lo(longest_start[1]),.mid_hi(longest_end[1]),
   .mid_len(longest[1]),.mid_second(second[1]),.near_lo(longest_start[2]),.near_hi(longest_end[2]),
   .near_len(longest[2]),.near_second(second[2]),.geometry(arm_geometry));
 end else begin : no_selected_geometry
  assign arm_geometry=128'd0;
 end endgenerate
 // Balanced and registered reductions. The final scan is y224, leaving
 // fifteen complete rows for these stages to settle before EOF publishes.
 wire [7:0] min0[32],min1[16],min2[8],min3[4],min4[2],min5[1];
 wire [7:0] max0[32],max1[16],max2[8],max3[4],max4[2],max5[1];
 wire [8:0] bar0[32],bar1[16],bar2[8],bar3[4],bar4[2],bar5[1];
 genvar st;
 generate
  for(st=0;st<32;st=st+1)begin : stats_leaf
   assign min0[st]=row_min[st];assign max0[st]=row_max[st];
   assign bar0[st]=transverse_q[st] ? 9'(scan_y(st)):9'd256;
  end

  for(st=0;st<16;st=st+1)begin : stats_level1
   assign min1[st]=min0[2*st]<min0[2*st+1] ? min0[2*st]:min0[2*st+1];
   assign max1[st]=max0[2*st]>max0[2*st+1] ? max0[2*st]:max0[2*st+1];
   assign bar1[st]=bar0[2*st]<bar0[2*st+1] ? bar0[2*st]:bar0[2*st+1];
  end
  for(st=0;st<8;st=st+1)begin : stats_level2
   assign min2[st]=min1[2*st]<min1[2*st+1] ? min1[2*st]:min1[2*st+1];
   assign max2[st]=max1[2*st]>max1[2*st+1] ? max1[2*st]:max1[2*st+1];
   assign bar2[st]=bar1[2*st]<bar1[2*st+1] ? bar1[2*st]:bar1[2*st+1];
  end
  for(st=0;st<4;st=st+1)begin : stats_level3
   assign min3[st]=min2[2*st]<min2[2*st+1] ? min2[2*st]:min2[2*st+1];
   assign max3[st]=max2[2*st]>max2[2*st+1] ? max2[2*st]:max2[2*st+1];
   assign bar3[st]=bar2[2*st]<bar2[2*st+1] ? bar2[2*st]:bar2[2*st+1];
  end
  for(st=0;st<2;st=st+1)begin : stats_level4
   assign min4[st]=min3[2*st]<min3[2*st+1] ? min3[2*st]:min3[2*st+1];
   assign max4[st]=max3[2*st]>max3[2*st+1] ? max3[2*st]:max3[2*st+1];
   assign bar4[st]=bar3[2*st]<bar3[2*st+1] ? bar3[2*st]:bar3[2*st+1];
  end
  for(st=0;st<1;st=st+1)begin : stats_level5
   assign min5[st]=min4[2*st]<min4[2*st+1] ? min4[2*st]:min4[2*st+1];
   assign max5[st]=max4[2*st]>max4[2*st+1] ? max4[2*st]:max4[2*st+1];
   assign bar5[st]=bar4[2*st]<bar4[2*st+1] ? bar4[2*st]:bar4[2*st+1];
  end
 endgenerate
 always_ff @(posedge clk)begin
  if(reset || frame_abort || (pixel_valid && sof))begin
   peak_q<=0;floor_q<=255;transverse_q<=0;first_bar_q<=256;fork_q<=0;
  end else begin
   peak_q<=max5[0];floor_q<=min5[0];transverse_q<=transverse;first_bar_q<=bar5[0];fork_q<=fork_hit;
  end
 end
 integer row,bin,peak,floor_min,wide_threshold,total[SCAN_ROWS],new_reference,first_bar_y;
 logic white,red,have_wide_threshold;
 logic [2:0] candidates,wide_branches;
 logic [31:0] lean_left,lean_right;
 logic upper_left,upper_right;
 integer stem_centre;
 always_comb begin
  row=y==60 ? 0:y==120 ? 1:y==180 ? 2:y==220 ? 3:y==8 ? 30:y==16 ? 31:4+((int'(y)-24)/8);
  if(row<0 || row>=SCAN_ROWS)row=0;
  bin=x<107 ? 0:x<213 ? 1:2;
  white=gray>row_threshold && row_threshold!=0;
  red=rgb565[15:11]>=18 && {1'b0,rgb565[15:11]}>(rgb565[10:5]>>1)+6'd8 &&
      {1'b0,rgb565[15:11]}>{1'b0,rgb565[4:0]}+6'd8;
  peak=int'(peak_q);floor_min=int'(floor_q);
  for(integer r=0;r<SCAN_ROWS;r=r+1)begin
   total[r]=int'(longest[r]);
   for(int b=0;b<3;b++)begin
    overlap_lo=int'(longest_start[r])>(b==0 ? 0:b==1 ? 107:213) ? int'(longest_start[r]):(b==0 ? 0:b==1 ? 107:213);
    overlap_hi=int'(longest_end[r])<(b==0 ? 106:b==1 ? 212:319) ? int'(longest_end[r]):(b==0 ? 106:b==1 ? 212:319);
    coherent_wide[r][b]=longest[r]!=0 && overlap_hi>=overlap_lo ? overlap_hi-overlap_lo+1:0;
   end
  end
  // Full transverse rows can have threshold=255 and zero within-row contrast.
  // Count using an adjacent usable threshold and compare across image rows.
  wide_threshold=208;have_wide_threshold=0;
  for(integer r=0;r<3;r=r+1)
   if(thresholds[r*8+:8]!=0 && thresholds[r*8+:8]<255)
    if(!have_wide_threshold || int'(thresholds[r*8+:8])<wide_threshold)begin
     wide_threshold=int'(thresholds[r*8+:8]);have_wide_threshold=1;
    end
  if(wide_threshold<int'(white_reference)-24)wide_threshold=int'(white_reference)-24;
  new_reference=0;
  for(integer r=0;r<3;r=r+1)
   if(int'(hits[r][0])+int'(hits[r][1])+int'(hits[r][2])>=4 &&
      int'(hits[r][0])+int'(hits[r][1])+int'(hits[r][2])<=160 &&
      int'(row_max[r])-int'(row_min[r])>=12 && int'(row_max[r])>new_reference)
    new_reference=int'(row_max[r]);
  for(integer r=0;r<SCAN_ROWS;r=r+1)
   // A side arm can be shorter than a full T when the stem is off-centre.
   transverse[r]=(r<30) && ((total[r]>=170 && (coherent_wide[r][0]>=65 || coherent_wide[r][2]>=65)) ||
     (total[r]>=110 && total[r]>=total[r<4 ? (r+1)%4:2]+45 && coherent_wide[r][1]>=20 &&
      (coherent_wide[r][0]>=80 || coherent_wide[r][2]>=80))) &&
     int'(row_max[r])+24>=int'(white_reference) && int'(row_max[r])-floor_min>=12;
  candidates=0;
  for(integer b=0;b<3;b=b+1)
   candidates[b]=solid[0][b] && solid[1][b] &&
                  int'(row_max[0])+24>=peak && int'(row_max[1])+24>=peak &&
                  int'(row_max[0])-int'(row_min[0])>=12 && int'(row_max[1])-int'(row_min[1])>=12;
  side_support=transverse_q;
  // A sloped bar can cross the left and right bins on neighbouring rows.
  // An extension must overlap a confirmed bar; disconnected specks cannot join it.
  for(integer r=5;r<30;r=r+1)
   if(total[r]>=80 && int'(row_max[r])+24>=int'(white_reference) &&
      transverse_q[r-1] && int'(longest_end[r])>=int'(longest_start[r-1])+7 &&
      int'(longest_end[r-1])>=int'(longest_start[r])+7)side_support[r]=1;
  for(integer r=4;r<29;r=r+1)
   if(total[r]>=80 && int'(row_max[r])+24>=int'(white_reference) &&
      transverse_q[r+1] && int'(longest_end[r])>=int'(longest_start[r+1])+7 &&
      int'(longest_end[r+1])>=int'(longest_start[r])+7)side_support[r]=1;
  wide_branches=0;first_bar_y=int'(first_bar_q);
  for(integer r=0;r<SCAN_ROWS;r=r+1)begin
   if(side_support[r] && coherent_wide[r][0]>=65)wide_branches[0]=1;
   if(side_support[r] && coherent_wide[r][2]>=65)wide_branches[2]=1;
  end
  // A shallow outgoing arm can remain in the centre image bin. Require
  // two overlapping narrow runs ABOVE a bar, leaning to its opposite side.
  // A same-side continuation of an ordinary bend cannot create a fork.
  stem_centre=(int'(longest_start[3])+int'(longest_end[3]))/2;
  lean_left=0;lean_right=0;upper_left=0;upper_right=0;
  for(integer r=4;r<32;r=r+1)begin
   if(first_bar_y<256 && scan_y(r)+8<=first_bar_y && !transverse_q[r] &&
      longest[3]>=8 && longest[3]<=110 && !transverse_q[3] &&
      total[r]>=8 && total[r]<=110 && int'(row_max[r])+24>=int'(white_reference) &&
      int'(row_max[r])-floor_min>=12)begin
    lean_left[r]=int'(longest_start[r])+int'(longest_end[r])<=2*stem_centre-40;
    lean_right[r]=int'(longest_start[r])+int'(longest_end[r])>=2*stem_centre+40;
   end
  end
  for(integer r=4;r<32;r=r+1)begin
   if(r!=29)begin
    if(lean_left[r] && lean_left[r==31 ? 4:r+1] &&
       longest_start[r]<=longest_start[r==31 ? 4:r+1] &&
       int'(longest_end[r])>=int'(longest_start[r==31 ? 4:r+1])+7 &&
       int'(longest_end[r==31 ? 4:r+1])>=int'(longest_start[r])+7)upper_left=1;
    if(lean_right[r] && lean_right[r==31 ? 4:r+1] &&
       longest_end[r]>=longest_end[r==31 ? 4:r+1] &&
       int'(longest_end[r])>=int'(longest_start[r==31 ? 4:r+1])+7 &&
       int'(longest_end[r==31 ? 4:r+1])>=int'(longest_start[r])+7)upper_right=1;
   end
  end
  if(wide_branches[2] && upper_left)wide_branches[0]=1;
  if(wide_branches[0] && upper_right)wide_branches[2]=1;
  // Neither the bar itself nor the incoming stem below it proves straight.
  // Top rows assess straight before an entering junction can park the robot.
  // Require a narrow white centre at least 16px ABOVE the first crossbar.
  for(integer r=0;r<SCAN_ROWS;r=r+1)
   if(first_bar_y<256 && scan_y(r)+16<=first_bar_y && !transverse_q[r] &&
      solid[r][1] && total[r]<=160 && int'(row_max[r])+24>=int'(white_reference) &&
      int'(row_max[r])-floor_min>=12)wide_branches[1]=1;
 end
 always_ff @(posedge clk)begin
  result_valid<=0;
  if(reset || frame_abort)begin
   active<=0;red_count<=0;bbox_stop<=0;branches<=0;good<=0;junction_near<=0;branch_geometry<=0;
   run_length<=0;wide_run<=0;wide_run_start<=0;row_threshold<=0;wide_row_threshold<=208;white_reference<=255;
   red_min_x<=319;red_max_x<=0;red_min_y<=239;red_max_y<=0;
   for(integer r=0;r<SCAN_ROWS;r=r+1)begin
    runs[r]<=0;solid[r]<=0;longest[r]<=0;longest_start[r]<=0;longest_end[r]<=0;row_min[r]<=255;row_max[r]<=0;
    second[r]<=0;second_start[r]<=0;second_end[r]<=0;
    for(integer b=0;b<3;b=b+1)begin hits[r][b]<=0;wide_hits[r][b]<=0;end
   end
   if(frame_abort)result_valid<=1;
  end else if(pixel_valid)begin
   if(sof)begin
    active<=1;red_count<=0;red_min_x<=319;red_max_x<=0;red_min_y<=239;red_max_y<=0;
    for(integer r=0;r<SCAN_ROWS;r=r+1)begin
     runs[r]<=0;solid[r]<=0;longest[r]<=0;longest_start[r]<=0;longest_end[r]<=0;row_min[r]<=255;row_max[r]<=0;
     second[r]<=0;second_start[r]<=0;second_end[r]<=0;
     for(integer b=0;b<3;b=b+1)begin hits[r][b]<=0;wide_hits[r][b]<=0;end
    end
   end
   if(active)begin
    if(red && x>=8 && x<312 && y>=20 && y<220)begin
     red_count<=red_count+1'b1;
     if(x<red_min_x)red_min_x<=x;if(x>red_max_x)red_max_x<=x;
     if(y<red_min_y)red_min_y<=y;if(y>red_max_y)red_max_y<=y;
    end
    if(scan)begin
     if(gray<row_min[row])row_min[row]<=gray;if(gray>row_max[row])row_max[row]<=gray;
     if(x==0)begin
      row_threshold<=y<90 ? thresholds[7:0]:y<150 ? thresholds[15:8]:thresholds[23:16];
      wide_row_threshold<=8'(wide_threshold);run_length<=0;wide_run<=0;wide_run_start<=0;
     end else begin
      if(white)begin hits[row][bin]<=hits[row][bin]+1'b1;run_length<=run_length+1'b1;end
      else run_length<=0;
      if(gray>wide_row_threshold)wide_hits[row][bin]<=wide_hits[row][bin]+1'b1;
      if(white && run_length==7 && runs[row]!=15)runs[row]<=runs[row]+1'b1;
      if(white && run_length>=7)begin
       for(int b=0;b<3;b++)begin
        // This bin must overlap at least four pixels of an >=8px connected run.
        if((int'(x)<(b==0?106:b==1?212:319) ? int'(x):(b==0?106:b==1?212:319))-
           (int'(x)-int'(run_length)>(b==0?0:b==1?107:213) ? int'(x)-int'(run_length):(b==0?0:b==1?107:213))+1>=4)
         solid[row][b]<=1;
       end
      end
      if(gray>wide_row_threshold)begin
       wide_run<=wide_run+1'b1;
       if(wide_run==0)wide_run_start<=x;
       if(wide_run+1'b1>longest[row])begin
        if((wide_run==0 ? x:wide_run_start)!=longest_start[row])begin
         second[row]<=longest[row];second_start[row]<=longest_start[row];second_end[row]<=longest_end[row];
        end
        longest[row]<=wide_run+1'b1;longest_start[row]<=wide_run==0 ? x:wide_run_start;longest_end[row]<=x;
       end else if((wide_run==0 ? x:wide_run_start)!=longest_start[row] && wide_run+1'b1>second[row])begin
        second[row]<=wide_run+1'b1;second_start[row]<=wide_run==0 ? x:wide_run_start;second_end[row]<=x;
       end
      end else wide_run<=0;
     end
    end
    if(eof)begin
     active<=0;result_valid<=1;good<=1;junction_near<=junction_near_hit;
     branch_geometry<={arm_geometry[127:16],16'(arm_frame_id+1'b1)};
     if(new_reference!=0)white_reference<=8'(new_reference);
     bbox_stop<=red_count>=96 && red_max_x-red_min_x>=7 && red_max_y-red_min_y>=7 &&
      int'(red_count)*2>=(int'(red_max_x)-int'(red_min_x)+1)*(int'(red_max_y)-int'(red_min_y)+1);
     branches<=((runs[0]>=2 || runs[1]>=2) ? candidates:3'b0) |
      ((|transverse_q) ? wide_branches:3'b0) | (((|fork_q) || path_fork) ? 3'b101:3'b0);
    end
   end
  end
 end
endmodule

// Frame-local coloured rectangle evidence. marker_stream supplies canonical
// RGB labels; white specular highlights and shadow holes are allowed inside
// the bounding box. Two qualifying colours remain ambiguous (multi-bit card).
module direction_card #(parameter integer WIDE_ROI=0,WIDE_Y0=20,WIDE_Y1=220)(input logic clk,reset,pixel_valid,sof,eof,frame_abort,
 input logic [8:0] x,input logic [7:0] y,input logic [15:0] rgb565,
 output logic [2:0] card);
 wire [2:0] colour={rgb565==16'hffe0,rgb565==16'h07e0,rgb565==16'h001f};
 wire roi=WIDE_ROI!=0 ? (x>=8 && x<312 && y>=WIDE_Y0 && y<WIDE_Y1):
                                  (x>=96 && x<224 && y>=60 && y<180);
 logic active;
 logic [8:0] density[3],band_density[3],peak_density;
 logic [20:0] strength[3],band_strength[3],peak_strength;
 logic [16:0] total[3];
 logic [8:0] hits[3][20];
 logic [3:0] rows[3][20];
 logic [19:0] row_seen[3],previous[3],dense[3];
 logic [2:0] region,band_region;
 wire band_end=x==319 && y[3:0]==15;
 // Balanced reduction trees keep the camera pixel-clock path short.
 wire [20:0] sum0[3][32],sum1[3][16],sum2[3][8],sum3[3][4],sum4[3][2],sum5[3][1];
 wire [8:0] den0[3][32],den1[3][16],den2[3][8],den3[3][4],den4[3][2],den5[3][1];
 genvar gc,gt;
 generate for(gc=0;gc<3;gc=gc+1)begin : reductions
  for(gt=0;gt<32;gt=gt+1)begin : leaves
   if(gt<20)begin
    assign sum0[gc][gt]=dense[gc][gt] ? (21'(hits[gc][gt]) << (hits[gc][gt]>=192 ? 2:hits[gc][gt]>=128 ? 1:0)):21'd0;
    assign den0[gc][gt]=rows[gc][gt]>=8 ? hits[gc][gt]:9'd0;
   end else begin assign sum0[gc][gt]=0;assign den0[gc][gt]=0;end
  end
  for(gt=0;gt<16;gt=gt+1)begin : level1
   assign sum1[gc][gt]=sum0[gc][2*gt]+sum0[gc][2*gt+1];
   assign den1[gc][gt]=den0[gc][2*gt]>den0[gc][2*gt+1] ? den0[gc][2*gt]:den0[gc][2*gt+1];
  end
  for(gt=0;gt<8;gt=gt+1)begin : level2
   assign sum2[gc][gt]=sum1[gc][2*gt]+sum1[gc][2*gt+1];
   assign den2[gc][gt]=den1[gc][2*gt]>den1[gc][2*gt+1] ? den1[gc][2*gt]:den1[gc][2*gt+1];
  end
  for(gt=0;gt<4;gt=gt+1)begin : level3
   assign sum3[gc][gt]=sum2[gc][2*gt]+sum2[gc][2*gt+1];
   assign den3[gc][gt]=den2[gc][2*gt]>den2[gc][2*gt+1] ? den2[gc][2*gt]:den2[gc][2*gt+1];
  end
  for(gt=0;gt<2;gt=gt+1)begin : level4
   assign sum4[gc][gt]=sum3[gc][2*gt]+sum3[gc][2*gt+1];
   assign den4[gc][gt]=den3[gc][2*gt]>den3[gc][2*gt+1] ? den3[gc][2*gt]:den3[gc][2*gt+1];
  end
  for(gt=0;gt<1;gt=gt+1)begin : level5
   assign sum5[gc][gt]=sum4[gc][2*gt]+sum4[gc][2*gt+1];
   assign den5[gc][gt]=den4[gc][2*gt]>den4[gc][2*gt+1] ? den4[gc][2*gt]:den4[gc][2*gt+1];
  end
 end endgenerate
 always_comb begin
  band_region=0;peak_strength=0;peak_density=0;
  for(int c=0;c<3;c++)if(density[c]>peak_density)peak_density=density[c];
  for(int c=0;c<3;c++)if(strength[c]>peak_strength)peak_strength=strength[c];
  for(int c=0;c<3;c++)begin
   dense[c]=0;band_strength[c]=sum5[c][0];band_density[c]=den5[c][0];
   for(int t=0;t<20;t++)dense[c][t]=hits[c][t]>=64 && rows[c][t]>=8;
   for(int t=0;t<20;t++)begin
    if(hits[c][t]>=96 && rows[c][t]>=8)band_region[c]=1;
    if(dense[c][t] && previous[c][t])band_region[c]=1;
    if(t>0)begin
     if(dense[c][t] && (dense[c][t-1] || previous[c][t-1]))band_region[c]=1;
    end
    if(t<19)begin
     if(dense[c][t] && previous[c][t+1])band_region[c]=1;
    end
   end
  end
 end
 always_ff @(posedge clk)begin
  if(reset || frame_abort)begin
   active<=0;card<=0;region<=0;
   for(int c=0;c<3;c++)begin
    density[c]<=0;strength[c]<=0;total[c]<=0;row_seen[c]<=0;previous[c]<=0;
    for(int t=0;t<20;t++)begin hits[c][t]<=0;rows[c][t]<=0;end
   end
  end else if(pixel_valid)begin
   if(sof)begin
    active<=1;region<=0;
    for(int c=0;c<3;c++)begin
     density[c]<=0;strength[c]<=0;total[c]<=0;row_seen[c]<=0;previous[c]<=0;
     for(int t=0;t<20;t++)begin hits[c][t]<=0;rows[c][t]<=0;end
    end
   end else if(active)begin
    for(int c=0;c<3;c++)begin
     if(roi && colour[c])begin
      total[c]<=total[c]+1'b1;
      hits[c][x[8:4]]<=hits[c][x[8:4]]+1'b1;
      if(!row_seen[c][x[8:4]])begin
       row_seen[c][x[8:4]]<=1;
       if(rows[c][x[8:4]]<15)rows[c][x[8:4]]<=rows[c][x[8:4]]+1'b1;
      end
     end
     if(x==319)row_seen[c]<=0;
     if(band_end)begin
      if(band_density[c]>density[c])density[c]<=band_density[c];
      strength[c]<=strength[c]+band_strength[c];
      region[c]<=region[c] || band_region[c];previous[c]<=dense[c];
      for(int t=0;t<20;t++)begin hits[c][t]<=0;rows[c][t]<=0;end
     end
     if(eof)card[c]<=(region[c] || band_region[c]) && 11'(density[c])*4>=11'(peak_density)*3 && {strength[c],2'b00}>={2'b00,peak_strength} && total[c]>=96 &&
                             total[c]<=(WIDE_ROI!=0 ? 57760:14592);
    end
    if(eof)active<=0;
   end
  end
 end
endmodule

