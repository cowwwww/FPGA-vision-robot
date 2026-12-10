// V33 geometry timing repair: every scan row occupies ten fixed microcycles.
// Normal-distance arithmetic is registered at differences/products/cross/abs.
// A complete two-label pass takes <600 clocks in the >4700-clock EOF margin.
module branch_arm_tracker(
 input logic clk,reset,abort_frame,start,
 input logic [251:0] lo0,hi0,len0,lo1,hi1,len1,
 input logic proof,input logic [33:0] seed_left,seed_right,
 input logic [8:0] stem_x,input logic [7:0] merge_y,
 input logic [8:0] mid_lo,mid_hi,mid_len,mid_second,near_lo,near_hi,near_len,near_second,
 output logic [127:0] geometry
);
 function automatic [9:0] abs10(input logic signed [9:0] a);
  abs10=a<0 ? $unsigned(-a):$unsigned(a);
 endfunction
 function automatic [19:0] abs20(input logic signed [19:0] a);
  abs20=a<0 ? $unsigned(-a):$unsigned(a);
 endfunction
 logic [8:0] fx[2],nx[2];logic [7:0] fy[2],ny[2];
 logic [1:0] tracked;logic [3:0] misses[2];
 logic [7:0] epoch;logic [15:0] sequence_id;
 logic busy,label_id,seeded_this;
 logic [4:0] row_index;logic [3:0] micro;
 logic [8:0] saved_stem;logic [7:0] saved_merge;
 logic [8:0] first_x,last_x,best_fx,best_nx;
 logic [7:0] first_y,last_y,best_fy,best_ny;
 logic [5:0] chain_count,best_count;
 logic [1:0] valid_result,unique_result,aligned_result,extended_result;
 logic [8:0] result_fx[2],result_nx[2];logic [7:0] result_fy[2],result_ny[2];
 wire [4:0] row_slot=row_index<28 ? row_index:5'd0;
 wire [7:0] row_y=8'd8+{row_slot,3'b0};
 wire [9:0] sum0={1'b0,lo0[9*row_slot+:9]}+{1'b0,hi0[9*row_slot+:9]};
 wire [9:0] sum1={1'b0,lo1[9*row_slot+:9]}+{1'b0,hi1[9*row_slot+:9]};
 wire [8:0] c0=sum0[9:1],c1=sum1[9:1];
 wire [9:0] mid_sum={1'b0,mid_lo}+{1'b0,mid_hi},near_sum={1'b0,near_lo}+{1'b0,near_hi};
 wire [8:0] mcentre=mid_sum[9:1],ncentre=near_sum[9:1];
 wire signed [9:0] old_dx=$signed({1'b0,nx[label_id]})-$signed({1'b0,fx[label_id]});
 wire signed [8:0] old_dy=$signed({1'b0,ny[label_id]})-$signed({1'b0,fy[label_id]});
 wire [9:0] old_norm=abs10(old_dx)+{1'b0,old_dy};
 wire pipe_reset=reset || abort_frame;
 wire [19:0] row_distance[2],seed_distance[4],match_distance[2],label_distance[2];
 wire [9:0] row_norm[2],seed_norm[4],match_norm[2],label_norm[2];
 branch_normal_pipeline drow0(.clk,.reset(pipe_reset),.px(c0),.py(row_y),.fx(fx[label_id]),.fy(fy[label_id]),.nx(nx[label_id]),.ny(ny[label_id]),.distance(row_distance[0]),.norm(row_norm[0]));
 branch_normal_pipeline drow1(.clk,.reset(pipe_reset),.px(c1),.py(row_y),.fx(fx[label_id]),.fy(fy[label_id]),.nx(nx[label_id]),.ny(ny[label_id]),.distance(row_distance[1]),.norm(row_norm[1]));
 branch_normal_pipeline ds0(.clk,.reset(pipe_reset),.px(seed_left[8:0]),.py(seed_left[16:9]),.fx(fx[0]),.fy(fy[0]),.nx(nx[0]),.ny(ny[0]),.distance(seed_distance[0]),.norm(seed_norm[0]));
 branch_normal_pipeline ds1(.clk,.reset(pipe_reset),.px(seed_left[25:17]),.py(seed_left[33:26]),.fx(fx[0]),.fy(fy[0]),.nx(nx[0]),.ny(ny[0]),.distance(seed_distance[1]),.norm(seed_norm[1]));
 branch_normal_pipeline ds2(.clk,.reset(pipe_reset),.px(seed_right[8:0]),.py(seed_right[16:9]),.fx(fx[1]),.fy(fy[1]),.nx(nx[1]),.ny(ny[1]),.distance(seed_distance[2]),.norm(seed_norm[2]));
 branch_normal_pipeline ds3(.clk,.reset(pipe_reset),.px(seed_right[25:17]),.py(seed_right[33:26]),.fx(fx[1]),.fy(fy[1]),.nx(nx[1]),.ny(ny[1]),.distance(seed_distance[3]),.norm(seed_norm[3]));
 branch_normal_pipeline dm0(.clk,.reset(pipe_reset),.px(mcentre),.py(8'd120),.fx(best_fx),.fy(best_fy),.nx(best_nx),.ny(best_ny),.distance(match_distance[0]),.norm(match_norm[0]));
 branch_normal_pipeline dm1(.clk,.reset(pipe_reset),.px(ncentre),.py(8'd180),.fx(best_fx),.fy(best_fy),.nx(best_nx),.ny(best_ny),.distance(match_distance[1]),.norm(match_norm[1]));
 branch_normal_pipeline dl0(.clk,.reset(pipe_reset),.px(result_fx[0]),.py(result_fy[0]),.fx(result_fx[1]),.fy(result_fy[1]),.nx(result_nx[1]),.ny(result_ny[1]),.distance(label_distance[0]),.norm(label_norm[0]));
 branch_normal_pipeline dl1(.clk,.reset(pipe_reset),.px(result_nx[0]),.py(result_ny[0]),.fx(result_fx[1]),.fy(result_fy[1]),.nx(result_nx[1]),.ny(result_ny[1]),.distance(label_distance[1]),.norm(label_norm[1]));
 wire seed_matches=tracked==0 || (tracked==3 &&
  seed_distance[0]<={5'd0,seed_norm[0],5'd0} && seed_distance[1]<={5'd0,seed_norm[1],5'd0} &&
  seed_distance[2]<={5'd0,seed_norm[2],5'd0} && seed_distance[3]<={5'd0,seed_norm[3],5'd0});
 wire [19:0] row_limit=({10'd0,row_norm[0]}<<4)+({10'd0,row_norm[0]}<<3);
 wire ok0=tracked[label_id] && row_norm[0]!=0 && len0[9*row_slot+:9]>=8 && len0[9*row_slot+:9]<=160 && row_distance[0]<=row_limit;
 wire ok1=tracked[label_id] && row_norm[1]!=0 && len1[9*row_slot+:9]>=8 && len1[9*row_slot+:9]<=160 && row_distance[1]<=row_limit;
 wire [19:0] distance_gap=row_distance[0]>=row_distance[1] ? row_distance[0]-row_distance[1]:row_distance[1]-row_distance[0];
 wire collision=ok0 && ok1 && distance_gap<{7'd0,row_norm[0],3'd0};
 wire mission_single=mid_len>=8 && mid_len<=110 && mid_second<8 && near_len>=8 && near_len<=110 && near_second<8;
 wire [19:0] match_limit=({10'd0,match_norm[0]}<<3)+({10'd0,match_norm[0]}<<2);
 wire selected_matches_rows=mission_single && best_fy<=120 && best_ny>=180 && match_distance[0]<=match_limit && match_distance[1]<=match_limit;
 wire label_collision=(&valid_result) && label_distance[0]<={7'd0,label_norm[0],3'd0} && label_distance[1]<={7'd0,label_norm[1],3'd0};
 // Registered selected candidate, followed by independent link/direction math.
 logic row_pick,row_collision;logic [8:0] chosen_q;
 logic signed [9:0] link_dx,chain_dx;
 logic signed [8:0] link_dy,chain_dy;
 logic [9:0] chain_norm,norm_q;
 logic signed [19:0] link_a,link_b,direction_a,direction_b,link_cross,direction_cross;
 logic [19:0] direction_scale;
 logic link_good,direction_good;
 wire [19:0] link_limit=({10'd0,norm_q}<<3)+({10'd0,norm_q}<<2);
 // Final segment predicates use the same arithmetic in their own microsteps.
 logic signed [9:0] eval_dx;logic signed [8:0] eval_dy;
 logic [9:0] eval_span;
 logic signed [19:0] eval_a,eval_b,eval_cross;
 logic [19:0] eval_scale,eval_abs;
 logic eval_good,eval_unique,eval_aligned;
 wire signed [9:0] centre_delta=$signed({1'b0,mcentre})-$signed({1'b0,ncentre});
 always_ff @(posedge clk)begin
  if(reset || abort_frame)begin
   geometry<=0;tracked<=0;epoch<=0;sequence_id<=0;busy<=0;label_id<=0;row_index<=0;micro<=0;seeded_this<=0;
   saved_stem<=160;saved_merge<=0;valid_result<=0;unique_result<=0;aligned_result<=0;extended_result<=0;
   first_x<=0;last_x<=0;first_y<=0;last_y<=0;best_fx<=0;best_nx<=0;best_fy<=0;best_ny<=0;chain_count<=0;best_count<=0;
   row_pick<=0;row_collision<=0;chosen_q<=0;link_dx<=0;chain_dx<=0;link_dy<=0;chain_dy<=0;chain_norm<=0;norm_q<=0;
   link_a<=0;link_b<=0;direction_a<=0;direction_b<=0;link_cross<=0;direction_cross<=0;direction_scale<=0;link_good<=0;direction_good<=0;
   eval_dx<=0;eval_dy<=0;eval_span<=0;eval_a<=0;eval_b<=0;eval_cross<=0;eval_scale<=0;eval_abs<=0;eval_good<=0;eval_unique<=0;eval_aligned<=0;
   for(integer a=0;a<2;a=a+1)begin
    fx[a]<=0;fy[a]<=0;nx[a]<=0;ny[a]<=0;misses[a]<=0;result_fx[a]<=0;result_fy[a]<=0;result_nx[a]<=0;result_ny[a]<=0;
   end
  end else if(start && !busy)begin
   sequence_id<=sequence_id+1'b1;busy<=1;label_id<=0;row_index<=0;micro<=0;
   chain_count<=0;best_count<=0;valid_result<=0;unique_result<=0;aligned_result<=0;extended_result<=0;seeded_this<=proof;
   if(proof)begin
    if(tracked==0 || !seed_matches)epoch<=epoch+1'b1;
    tracked<=3;misses[0]<=0;misses[1]<=0;saved_stem<=stem_x;saved_merge<=merge_y;
    fx[0]<=seed_left[8:0];fy[0]<=seed_left[16:9];nx[0]<=seed_left[25:17];ny[0]<=seed_left[33:26];
    fx[1]<=seed_right[8:0];fy[1]<=seed_right[16:9];nx[1]<=seed_right[25:17];ny[1]<=seed_right[33:26];
   end
  end else if(busy)begin
   if(row_index<28)begin
    micro<=micro+1'b1;
    case(micro)
     // 0..3 allow row mux/differences/products/cross/abs to settle in real FFs.
     4:begin
      row_pick<=(ok0 || ok1) && !collision;row_collision<=collision;
      chosen_q<=ok0 && (!ok1 || row_distance[0]<row_distance[1]) ? c0:c1;
     end
     5:begin
      link_dx<=$signed({1'b0,chosen_q})-$signed({1'b0,last_x});link_dy<=$signed({1'b0,row_y})-$signed({1'b0,last_y});
      chain_dx<=$signed({1'b0,chosen_q})-$signed({1'b0,first_x});chain_dy<=$signed({1'b0,row_y})-$signed({1'b0,first_y});
      norm_q<=old_norm;
     end
     6:begin
      link_a<=link_dx*old_dy;link_b<=old_dx*link_dy;
      direction_a<=chain_dx*old_dy;direction_b<=old_dx*chain_dy;
      chain_norm<=abs10(chain_dx)+{1'b0,chain_dy};
     end
     7:begin
      link_cross<=link_a-link_b;direction_cross<=direction_a-direction_b;
      direction_scale<=norm_q*chain_norm;
     end
     8:begin
      link_good<=chain_count!=0 && link_dy<=16 && abs20(link_cross)<=link_limit;
      direction_good<=chain_dy>0 && {abs20(direction_cross),2'b0}<={2'b0,direction_scale};
     end
     9:begin
      if(row_collision)chain_count<=0;
      if(row_pick)begin
       if(!link_good)begin first_x<=chosen_q;first_y<=row_y;chain_count<=1;end
       else begin
        chain_count<=chain_count+1'b1;
        if(direction_good && chain_count+1'b1>=best_count)begin
         best_count<=chain_count+1'b1;best_fx<=first_x;best_fy<=first_y;best_nx<=chosen_q;best_ny<=row_y;
        end
       end
       last_x<=chosen_q;last_y<=row_y;
      end
      row_index<=row_index+1'b1;micro<=0;
     end
     default:begin end
    endcase
   end else if(row_index==28)begin
    micro<=micro+1'b1;
    case(micro)
     0:begin eval_dx<=$signed({1'b0,best_nx})-$signed({1'b0,best_fx});eval_dy<=$signed({1'b0,best_ny})-$signed({1'b0,best_fy});end
     1:begin eval_a<=eval_dx*old_dy;eval_b<=old_dx*eval_dy;eval_span<=abs10(eval_dx)+{1'b0,eval_dy};end
     2:begin eval_cross<=eval_a-eval_b;eval_scale<=old_norm*eval_span;end
     3:eval_abs<=abs20(eval_cross);
     4:eval_good<=best_count>=2 && eval_span>=24 && eval_dy>0 && {eval_abs,2'b0}<={2'b0,eval_scale};
     5:begin
      eval_unique<=eval_good && selected_matches_rows;
      eval_aligned<=eval_good && selected_matches_rows && {abs10(eval_dx),2'b0}<={3'b0,eval_dy} &&
       mcentre>=128 && mcentre<=192 && ncentre>=120 && ncentre<=200 && abs10(centre_delta)<=24;
     end
     6:begin
      valid_result[label_id]<=eval_good || seeded_this;extended_result[label_id]<=eval_good;
      unique_result[label_id]<=eval_unique;aligned_result[label_id]<=eval_aligned;
      if(eval_good)begin result_fx[label_id]<=best_fx;result_fy[label_id]<=best_fy;result_nx[label_id]<=best_nx;result_ny[label_id]<=best_ny;end
      else begin result_fx[label_id]<=fx[label_id];result_fy[label_id]<=fy[label_id];result_nx[label_id]<=nx[label_id];result_ny[label_id]<=ny[label_id];end
      row_index<=29;micro<=0;
     end
     default:begin end
    endcase
   end else if(!label_id)begin
    label_id<=1;row_index<=0;micro<=0;chain_count<=0;best_count<=0;
   end else if(micro<5)micro<=micro+1'b1;
   else begin
    // Both result segments have now traversed the four-stage collision pipes.
    // A disputed extension never poisons the next-frame identity anchors.
    for(integer a=0;a<2;a=a+1)begin
     if(extended_result[a] && !label_collision)begin
      fx[a]<=result_fx[a];fy[a]<=result_fy[a];nx[a]<=result_nx[a];ny[a]<=result_ny[a];misses[a]<=0;
     end else if(!seeded_this)begin if(misses[a]>=5)tracked[a]<=0;else misses[a]<=misses[a]+1'b1;end
    end
    if(label_collision && seeded_this)
     geometry<={11'd0,saved_merge,saved_stem,ny[1],nx[1],fy[1],fx[1],ny[0],nx[0],fy[0],fx[0],1'b1,(|tracked),2'b0,2'b0,2'b11,epoch,sequence_id};
    else geometry<={11'd0,saved_merge,saved_stem,result_ny[1],result_nx[1],result_fy[1],result_fx[1],
     result_ny[0],result_nx[0],result_fy[0],result_fx[0],seeded_this,(|tracked),
     (label_collision ? 2'b0:aligned_result),(label_collision ? 2'b0:unique_result),(label_collision ? 2'b0:valid_result),epoch,sequence_id};
    busy<=0;
   end
  end
 end
endmodule

// Four registered stages, exact integer cross product for bounded image coords.
module branch_normal_pipeline(
 input logic clk,reset,input logic [8:0] px,fx,nx,input logic [7:0] py,fy,ny,
 output logic [19:0] distance,output logic [9:0] norm
);
 logic signed [9:0] ax,bx;
 logic signed [8:0] ay,by;
 logic signed [19:0] prod_a,prod_b,cross_value;
 logic [9:0] norm2,norm3;
 always_ff @(posedge clk)begin
  if(reset)begin ax<=0;bx<=0;ay<=0;by<=0;prod_a<=0;prod_b<=0;cross_value<=0;distance<=0;norm2<=0;norm3<=0;norm<=0;end
  else begin
   ax<=$signed({1'b0,px})-$signed({1'b0,fx});bx<=$signed({1'b0,nx})-$signed({1'b0,fx});
   ay<=$signed({1'b0,py})-$signed({1'b0,fy});by<=$signed({1'b0,ny})-$signed({1'b0,fy});
   prod_a<=ax*by;prod_b<=ay*bx;
   norm2<=(bx<0 ? $unsigned(-bx):$unsigned(bx))+{1'b0,by};
   cross_value<=prod_a-prod_b;norm3<=norm2;
   distance<=cross_value<0 ? $unsigned(-cross_value):$unsigned(cross_value);norm<=norm3;
  end
 end
endmodule
