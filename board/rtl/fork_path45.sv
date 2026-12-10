// Frame-local connected fork proof. Separate segmentation preserves the legacy
// crossbar/stop detector. Row-local exposure avoids a bright stem erasing arms.
// A bounded sequential walk accepts a gradual merge, then two connected trunk
// rows. It never bridges a missing scan row or accepts parallel/disjoint lines.
module fork_path45(
 input logic clk,reset,pixel_valid,sof,eof,frame_abort,
 input logic [8:0] x,input logic [7:0] y,gray,
 output logic found,near_fork,
 output logic [33:0] seed_left,seed_right,
 output logic [8:0] stem_x,output logic [7:0] merge_y,
 output wire [251:0] lo0,hi0,len0,lo1,hi1,len1
);
 logic active;
 logic [8:0] a[28],b[28],n[28],c[28],d[28],m[28];
 logic [7:0] threshold[28],low[28],high[28];
 logic [8:0] run,start_x;logic [1:0] gap;
 wire scan=y>=8 && y<=224 && y[2:0]==0;
 wire [4:0] slot=(y>>3)-1'b1;
 wire [8:0] next_run=run+9'(gap)+1'b1;
 wire [7:0] span=high[slot]-low[slot];
 // 3/4 of the local range, with at least 24 grey levels below peak.
 wire [7:0] margin=(span>>2)>24 ? (span>>2):8'd24;
 wire [7:0] next_threshold=high[slot]>margin ? high[slot]-margin:8'd0;
 genvar g;
 generate for(g=0;g<28;g++)begin : pack
  assign lo0[9*g+:9]=a[g];assign hi0[9*g+:9]=b[g];assign len0[9*g+:9]=n[g];
  assign lo1[9*g+:9]=c[g];assign hi1[9*g+:9]=d[g];assign len1[9*g+:9]=m[g];
 end endgenerate
 always_ff @(posedge clk)begin
  if(reset || frame_abort)begin
   active<=0;run<=0;start_x<=0;gap<=0;
   for(integer i=0;i<28;i++)begin a[i]<=0;b[i]<=0;n[i]<=0;c[i]<=0;d[i]<=0;m[i]<=0;threshold[i]<=180;low[i]<=255;high[i]<=0;end
  end else if(pixel_valid)begin
   if(sof)begin
    active<=1;run<=0;gap<=0;
    for(integer i=0;i<28;i++)begin a[i]<=0;b[i]<=0;n[i]<=0;c[i]<=0;d[i]<=0;m[i]<=0;low[i]<=255;high[i]<=0;end
   end else if(active)begin
    if(scan)begin
     if(gray<low[slot])low[slot]<=gray;
     if(gray>high[slot])high[slot]<=gray;
     if(x==0)begin run<=0;gap<=0;start_x<=0;end
     else if(gray>threshold[slot])begin
      run<=next_run;gap<=0;if(run==0)start_x<=x;
      if(next_run>n[slot])begin
       if((run==0 ? x:start_x)!=a[slot])begin m[slot]<=n[slot];c[slot]<=a[slot];d[slot]<=b[slot];end
       n[slot]<=next_run;a[slot]<=run==0 ? x:start_x;b[slot]<=x;
      end else if((run==0 ? x:start_x)!=a[slot] && next_run>m[slot])begin
       m[slot]<=next_run;c[slot]<=run==0 ? x:start_x;d[slot]<=x;
      end
     end else if(run!=0 && gap<2)gap<=gap+1'b1;
     else begin run<=0;gap<=0;end
     if(x==319)threshold[slot]<=next_threshold;
    end
    if(eof)active<=0;
   end
  end
 end
 function automatic logic overlap(input logic [8:0] l0,h0,l1,h1);
  overlap=({1'b0,h0}>={1'b0,l1}+10'd3)&&({1'b0,h1}>={1'b0,l0}+10'd3);
 endfunction
 localparam IDLE=0,LOAD_A=1,CHECK_A=2,LOAD_B=3,CHECK_B=4,LOAD_NEXT=5,CHECK_NEXT=6,NEXT_C=7;
 logic [2:0] state;
 logic [4:0] candidate,index;
 logic [3:0] depth,trunk_count;
 logic merged;
 logic [8:0] ql,qh,qlen,sl,sh,slen,ls,le,rs,re;
 logic [7:0] contrast_q;
 logic [8:0] pl,ph,pr,pt,previous_l,previous_h,merge_width;
 logic [33:0] left_work,right_work;
 logic [7:0] merge_work;
 wire two_runs=slen>=8 && qlen<=160 && {1'b0,rs}>={1'b0,le}+10'd3 && contrast_q>=12;
 wire pair_ok=two_runs && {1'b0,rs}>={1'b0,le}+10'd8;
 wire pair_link=overlap(pl,ph,ls,le) && overlap(pr,pt,rs,re) &&
   ({1'b0,pr}-{1'b0,ph}+10'd4>={1'b0,rs}-{1'b0,le});
 wire single_ok=qlen>=8 && qlen<=240 && slen<8;
 wire [7:0] row_y=8'd8+{index,3'b0};
 wire [9:0] lc={1'b0,ls}+{1'b0,le},rc={1'b0,rs}+{1'b0,re},sc={1'b0,ql}+{1'b0,qh};
 always_ff @(posedge clk)begin
  if(reset || frame_abort || (pixel_valid && sof))begin
   found<=0;near_fork<=0;seed_left<=0;seed_right<=0;stem_x<=160;merge_y<=0;
   state<=IDLE;candidate<=0;index<=0;depth<=0;trunk_count<=0;merged<=0;
   ql<=0;qh<=0;qlen<=0;sl<=0;sh<=0;slen<=0;ls<=0;le<=0;rs<=0;re<=0;contrast_q<=0;
   pl<=0;ph<=0;pr<=0;pt<=0;previous_l<=0;previous_h<=0;merge_width<=0;left_work<=0;right_work<=0;merge_work<=0;
  end else if(active && pixel_valid && y==225 && x==0)begin
   candidate<=0;index<=0;state<=LOAD_A;
  end else begin
   case(state)
    LOAD_A,LOAD_B,LOAD_NEXT:begin
     ql<=a[index];qh<=b[index];qlen<=n[index];sl<=c[index];sh<=d[index];slen<=m[index];
     ls<=a[index]<c[index] ? a[index]:c[index];le<=a[index]<c[index] ? b[index]:d[index];
     rs<=a[index]<c[index] ? c[index]:a[index];re<=a[index]<c[index] ? d[index]:b[index];
     contrast_q<=high[index]-low[index];state<=state+1'b1;
    end
    CHECK_A:begin
     if(pair_ok)begin
      pl<=ls;ph<=le;pr<=rs;pt<=re;
      left_work[16:0]<={row_y,lc[9:1]};right_work[16:0]<={row_y,rc[9:1]};
      index<=index+1'b1;state<=LOAD_B;
     end else state<=NEXT_C;
    end
    CHECK_B:begin
     if(pair_ok && pair_link)begin
      pl<=ls;ph<=le;pr<=rs;pt<=re;
      left_work[33:17]<={row_y,lc[9:1]};right_work[33:17]<={row_y,rc[9:1]};
      index<=index+1'b1;depth<=2;merged<=0;trunk_count<=0;state<=LOAD_NEXT;
     end else state<=NEXT_C;
    end
    CHECK_NEXT:begin
     if(!merged && two_runs && pair_link)begin
      pl<=ls;ph<=le;pr<=rs;pt<=re;
      left_work<={row_y,lc[9:1],left_work[33:17]};right_work<={row_y,rc[9:1],right_work[33:17]};
      state<=LOAD_NEXT;
     end else if(!merged && single_ok && overlap(pl,ph,ql,qh) && overlap(pr,pt,ql,qh))begin
      merged<=1;merge_width<=qlen;merge_work<=row_y;previous_l<=ql;previous_h<=qh;state<=LOAD_NEXT;
     end else if(merged && single_ok && overlap(previous_l,previous_h,ql,qh))begin
      previous_l<=ql;previous_h<=qh;trunk_count<=trunk_count+1'b1;state<=LOAD_NEXT;
      if(trunk_count>=1 && qlen<=110 && {1'b0,merge_width}>={1'b0,qlen}+10'd8)begin
       found<=1;seed_left<=left_work;seed_right<=right_work;stem_x<=sc[9:1];merge_y<=merge_work;
       near_fork<=merge_work>=184;state<=NEXT_C;
      end
     end else state<=NEXT_C;
     index<=index+1'b1;depth<=depth+1'b1;
     if(index>=27 || depth>=9)state<=NEXT_C;
    end
    NEXT_C:begin
     if(candidate>=23)state<=IDLE;
     else begin candidate<=candidate+1'b1;index<=candidate+1'b1;state<=LOAD_A;end
    end
    default:state<=IDLE;
   endcase
  end
 end
endmodule
