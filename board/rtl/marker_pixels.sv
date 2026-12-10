// Check the centre patch of a real card while the motors are disabled.
// In normal use each pixel gets one label: blue, green, yellow, red or none.
module marker_pixels(input logic clk,reset,pixel_valid,sof,eof,frame_abort,
 input logic [8:0] x,input logic [7:0] y,input logic [15:0] rgb,
 input logic teach,input logic [1:0] slot,output logic [3:0] learned,
 output logic [3:0] label);
 wire [4:0] r=rgb[15:11],g=rgb[10:6],b=rgb[4:0];
 function automatic logic [4:0] gap(input logic [4:0] a,c);
  return a>c ? a-c:c-a;
 endfunction
 // HSV/HSB hue sectors expressed by cross products (no pixel-rate divider).
 // H: red 330..360/0..15, yellow 35..80, green >80..170, blue 190..270.
 // S >= 25%, V >= 3/31, chroma >= 2/31; yellow additionally S >= 40%; red S >= 40%, V >= 5/31.
 // Orange/brown and cyan/purple gaps deliberately have no automatic label.
 function automatic logic [3:0] classify(input logic [4:0] cr,cg,cb);
  integer vr,vg,vb,value_hi,value_lo,chroma;
  begin
   vr=int'(cr);vg=int'(cg);vb=int'(cb);
   value_hi=vr>vg ? vr:vg;value_hi=value_hi>vb ? value_hi:vb;
   value_lo=vr<vg ? vr:vg;value_lo=value_lo<vb ? value_lo:vb;
   chroma=value_hi-value_lo;classify=0;
   if(value_hi>=3 && chroma>=2 && chroma*4>=value_hi)begin
    if(vr==value_hi)begin
     if(((vg>=vb && (vg-vb)*4<=chroma) ||
         (vb>vg && (vb-vg)*2<=chroma)) &&
        value_hi>=5 && chroma*5>=value_hi*2)classify=8;
     else if(vg>=vb && (vg-vb)*12>=chroma*7 && chroma*5>=value_hi*2)classify=4;
    end else if(vg==value_hi)begin
     if((vr-vb)*3>=chroma*2)begin
      if(chroma*5>=value_hi*2)classify=4;
     end
     else if((vb-vr)*6<=chroma*5)classify=2;
    end else if((vg-vr)*6<=chroma*5 && (vr-vg)*2<=chroma)classify=1;
   end
  end
 endfunction
 logic [12:0] sum_r,sum_g,sum_b;
 wire [14:0] sample_rgb={sum_r[12:8],sum_g[12:8],sum_b[12:8]};
 wire [3:0] sample_label=classify(sample_rgb[14:10],sample_rgb[9:5],sample_rgb[4:0]);
 // Match hue after subtracting the common white component. Cross products
 // remove exposure scaling without a divider in the pixel path.
 function automatic logic hue_match(input logic [14:0] a,c);
  logic [4:0] ar,ag,ab,cr,cg,cb,al,cl,ah,ch;
  logic [9:0] product;
  logic signed [10:0] limit,dr,dg,db;
  begin
   ar=a[14:10];ag=a[9:5];ab=a[4:0];
   cr=c[14:10];cg=c[9:5];cb=c[4:0];
   al=ar<ag ? ar:ag;al=al<ab ? al:ab;
   cl=cr<cg ? cr:cg;cl=cl<cb ? cl:cb;
   ar=ar-al;ag=ag-al;ab=ab-al;cr=cr-cl;cg=cg-cl;cb=cb-cl;
   ah=ar>ag ? ar:ag;ah=ah>ab ? ah:ab;
   ch=cr>cg ? cr:cg;ch=ch>cb ? ch:cb;
   dr=$signed({1'b0,10'(ar*ch)})-$signed({1'b0,10'(cr*ah)});
   dg=$signed({1'b0,10'(ag*ch)})-$signed({1'b0,10'(cg*ah)});
   db=$signed({1'b0,10'(ab*ch)})-$signed({1'b0,10'(cb*ah)});
   product=ah*ch;limit=$signed({3'b000,product[9:2]});
   hue_match=(a[14:10]>=5 || a[9:5]>=5 || a[4:0]>=5) &&
             ah>=3 && ch>=3 && dr<=limit && dr>=-limit &&
             dg<=limit && dg>=-limit && db<=limit && db>=-limit;
  end
 endfunction
 logic [14:0] reference[4];
 logic [3:0] hue_hits,conflicts;
 wire [3:0] automatic_label=classify(r,g,b);
 genvar ci;
 generate for(ci=0;ci<4;ci=ci+1)begin : calibrated_hue
  assign hue_hits[ci]=learned[ci] && hue_match({r,g,b},reference[ci]);
  assign conflicts[ci]=learned[ci] && slot!=2'(ci) && hue_match(sample_rgb,reference[ci]);
 end endgenerate
 logic saved,active;
 // Each learned slot takes effect immediately; other colours retain defaults.
 always_comb begin
  label=0;
  case(hue_hits)
   1,2,4,8:label=hue_hits;
   0:if((automatic_label & learned)==0)label=automatic_label;
   default:label=0;
  endcase
 end
 always_ff @(posedge clk)begin
  if(reset)begin
   learned<=0;saved<=0;active<=0;sum_r<=0;sum_g<=0;sum_b<=0;
   for(int i=0;i<4;i++)reference[i]<=0;
  end else begin
   if(!teach)saved<=0;
   if(frame_abort)active<=0;
   else if(pixel_valid)begin
    if(sof)begin active<=1;sum_r<=0;sum_g<=0;sum_b<=0;end
    if(x>=152 && x<168 && y>=112 && y<128)begin
     sum_r<=sum_r+13'(r);sum_g<=sum_g+13'(g);sum_b<=sum_b+13'(b);
    end
    if(eof)begin
     active<=0;
     if(active && teach && !saved && conflicts==0 &&
        (sample_label==0 || sample_label==(4'b0001 << slot)) &&
        (gap(sample_rgb[14:10],sample_rgb[9:5])>=3 ||
         gap(sample_rgb[14:10],sample_rgb[4:0])>=3 || gap(sample_rgb[9:5],sample_rgb[4:0])>=3))begin
      reference[slot]<=sample_rgb;learned[slot]<=1;saved<=1;
     end
    end
   end
  end
 end
endmodule

// Select the continuous colour run crossing the remembered tape centre.
// Remote coloured speckles cannot invalidate a sound on-track strip.
module box_line(input logic clk,reset,pixel_valid,sof,eof,frame_abort,enable,
 input logic [8:0] x,input logic [7:0] y,gray,input logic [3:0] label,
 input logic [53:0] edges,input logic [2:0] valid_rows,output logic [7:0] track_gray);
 wire direction=label==1 || label==2 || label==4;
 wire [1:0] row=y==60 ? 0:y==120 ? 1:2;
 wire scan=y==60 || y==120 || y==180;
 logic [8:0] first[3],last[3],centre[3],anchor[3];
 logic [3:0] anchor_age[3];
 logic [2:0] seen,guide,anchored;
 logic run_active;
 logic [8:0] run_first,run_last;
 logic [3:0] run_label;
 wire same_run=run_active && direction && label==run_label && int'(x)-int'(run_last)<=3;
 wire finish_run=run_active && ((direction && !same_run) ||
                   (!direction && int'(x)-int'(run_last)>=3) || x==319);
 wire [8:0] end_x=(x==319 && same_run) ? x:run_last;
 wire [9:0] run_width={1'b0,end_x}-{1'b0,run_first}+10'd1;
 always_comb begin
  track_gray=gray;
  if(enable && direction && scan)
   track_gray=(guide[row] && x+9'd12>=centre[row] && x<=centre[row]+9'd12) ? 255:0;
 end
 always_ff @(posedge clk)begin
  if(reset || frame_abort)begin
   seen<=0;guide<=0;anchored<=0;run_active<=0;run_first<=0;run_last<=0;run_label<=0;
   for(int i=0;i<3;i++)begin centre[i]<=160;anchor[i]<=160;first[i]<=0;last[i]<=0;anchor_age[i]<=15;end
  end else if(pixel_valid)begin
   if(sof)begin
    seen<=0;run_active<=0;
    for(int i=0;i<3;i++)begin
     if(valid_rows[i])begin
      anchor[i]<=9'((10'(edges[i*9+:9])+10'(edges[27+i*9+:9]))>>1);anchored[i]<=1;anchor_age[i]<=0;
     end else if(guide[i])begin anchor[i]<=centre[i];anchor_age[i]<=0;end
     else if(anchor_age[i]<8)anchor_age[i]<=anchor_age[i]+1'b1;
     else anchored[i]<=0;
    end
   end
   if(scan)begin
    if(x==0)begin run_active<=direction;run_first<=0;run_last<=0;run_label<=label;end
    else begin
     if(finish_run)begin
      if(anchored[row] && run_width>=8 && run_width<=208 && run_first>0 && end_x<319 &&
         run_first<=anchor[row] && end_x>=anchor[row])begin
       seen[row]<=1;first[row]<=run_first;last[row]<=end_x;
      end
      run_active<=0;
     end
     if(direction)begin
      run_active<=1;run_last<=x;
      if(!same_run)begin run_first<=x;run_label<=label;end
     end
     if(x==319)run_active<=0;
    end
   end
   if(eof)for(int i=0;i<3;i++)begin
    guide[i]<=anchored[i] && seen[i];
    if(seen[i])centre[i]<=9'((10'(first[i])+10'(last[i]))>>1);
   end
  end
 end
endmodule

// Register the pixel and its coordinates together before the line detector.
module marker_stream #(parameter integer COMMAND_MAP=0,PIPELINE_LABEL=0)(
 input logic clk,reset,valid_in,sof_in,eof_in,abort_in,teach,enable,
 input logic [1:0] slot,input logic [8:0] x_in,input logic [7:0] y_in,gray_in,
 input logic [15:0] rgb_in,input logic [53:0] edges,input logic [2:0] valid_rows,
 output logic [3:0] learned,output logic pixel_valid,sof,eof,frame_abort,
 output logic [8:0] x,output logic [7:0] y,gray,track_gray,output logic [15:0] marker_rgb);
 wire [3:0] label;
 logic [3:0] command_label;
 wire [7:0] guided;
 // White tape under a moderate blue AWB cast can satisfy the broad legacy
 // hue sector. A LEFT command additionally needs blue to dominate BOTH
 // other channels. This also rejects cyan-green drifting toward blue.
 // Preserve raw physical classification/teaching and historical fixtures.
 function automatic logic strong_blue(input logic [15:0] colour);
  integer br,bg,bb,margin;
  begin
   br=int'(colour[15:11]);bg=int'(colour[10:6]);bb=int'(colour[4:0]);
   margin=(3*bb+7)/8;if(margin<5)margin=5;
   strong_blue=bb>=br+margin && bb>=bg+margin;
  end
 endfunction
 // A small green cast on neutral speckled floor must not latch STOP.
 // Saturated green dominates both other channels; the actual mounted green
 // strip is cyan-shifted (B near G), so also admit strongly red-deficient
 // green inside the existing physical hue sector. A symmetric G-B margin
 // alone would reject that real strip. No new hue sectors are introduced.
 function automatic logic strong_green(input logic [15:0] colour);
  integer gr,gg,gb,margin,cyan_margin;
  begin
   gr=int'(colour[15:11]);gg=int'(colour[10:6]);gb=int'(colour[4:0]);
   margin=(3*gg+7)/8;if(margin<4)margin=4;
   cyan_margin=(5*gg+7)/8;if(cyan_margin<4)cyan_margin=4;
   strong_green=gg>=6 && ((gg>=gr+margin && gg>=gb+margin) || gg>=gr+cyan_margin);
  end
 endfunction
 // The reader and teaching slots describe PHYSICAL hues: 1 blue, 2 green,
 // 4 yellow, 8 red. Downstream RGB is a canonical COMMAND encoding, not
 // the camera colour: 1 LEFT, 2 legacy STRAIGHT, 4 RIGHT, 8 STOP.
 // Keep the historical mapping as the default for historical test fixtures.
 // V31 board/real-camera tops explicitly select blue-left/red-right/green-stop.
 always_comb begin
  command_label=label;
  if(COMMAND_MAP==1)begin
   case(label)
    1:command_label=strong_blue(rgb_in) ? 1:0;
    8:command_label=4;
    2:command_label=strong_green(rgb_in) ? 8:0;
    default:command_label=0; // Yellow is ignored, including strip guidance.
   endcase
  end
 end
 marker_pixels reader(.clk,.reset,.pixel_valid(valid_in),.sof(sof_in),.eof(eof_in),.frame_abort(abort_in),
  .x(x_in),.y(y_in),.rgb(rgb_in),.teach,.slot,.learned,.label);
 // V33 native timing: separate colour classification from row/box updates.
 // Delay every pixel sideband together so the label cannot move to a neighbour.
 logic shape_valid,shape_sof,shape_eof,shape_abort;
 logic [8:0] shape_x;
 logic [7:0] shape_y,shape_gray;
 logic [3:0] shape_label;
 generate if(PIPELINE_LABEL!=0)begin : registered_label
  always_ff @(posedge clk)begin
   if(reset)begin
    shape_valid<=0;shape_sof<=0;shape_eof<=0;shape_abort<=0;
    shape_x<=0;shape_y<=0;shape_gray<=0;shape_label<=0;
   end else begin
    shape_valid<=valid_in;shape_sof<=sof_in;shape_eof<=eof_in;shape_abort<=abort_in;
    shape_x<=x_in;shape_y<=y_in;shape_gray<=gray_in;shape_label<=command_label;
   end
  end
 end else begin : direct_label
  assign shape_valid=valid_in,shape_sof=sof_in,shape_eof=eof_in,shape_abort=abort_in;
  assign shape_x=x_in,shape_y=y_in,shape_gray=gray_in,shape_label=command_label;
 end endgenerate
 box_line line_shape(.clk,.reset,.pixel_valid(shape_valid),.sof(shape_sof),.eof(shape_eof),.frame_abort(shape_abort),
  .enable,.x(shape_x),.y(shape_y),.gray(shape_gray),.label(shape_label),.edges,.valid_rows,.track_gray(guided));
 always_ff @(posedge clk)begin
  pixel_valid<=shape_valid && !reset;sof<=shape_sof && !reset;eof<=shape_eof && !reset;frame_abort<=shape_abort && !reset;
  x<=shape_x;y<=shape_y;gray<=shape_gray;track_gray<=guided;
  case(shape_label)
   1:marker_rgb<=16'h001f;
   2:marker_rgb<=16'h07e0;
   4:marker_rgb<=16'hffe0;
   8:marker_rgb<=16'hf800;
   default:marker_rgb<=0;
  endcase
 end
endmodule




