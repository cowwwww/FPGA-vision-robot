#include "Vv21_corner_top.h"
#include "verilated.h"
#include <algorithm>
#include <iostream>
#include <stdexcept>
Vv21_corner_top d;
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}
void ticks(int n){while(n--)tick();}
int l(){return int16_t(d.motor_left);}int rr(){return int16_t(d.motor_right);}
void ck(bool v,const char*s){if(!v)throw std::runtime_error(s);}
void reset(int mode){d.arst=1;d.bypass=mode;d.threshold=0;d.dark_line=0;d.stop_event=0;d.release_event=0;d.pixel_valid=0;d.sof=0;d.eof=0;d.frame_abort=0;d.sensor_required=0;d.distance_sample=0;d.distance_valid=0;d.distance_mm=0;ticks(8);d.arst=0;ticks(8);d.release_event=1;tick();d.release_event=0;}
void frame(int n,int m,int f){for(int y=0;y<240;y++)for(int x=0;x<320;x++){
 // Continuous slanted stripe, not disconnected row fixtures.
 int c=y<=120?f+(m-f)*(y-60)/60:m+(n-m)*(y-120)/60;
 bool white=n>=0&&x>=c-16&&x<=c+16;
 d.pixel_valid=1;d.sof=x==0&&y==0;d.eof=x==319&&y==239;d.x=x;d.y=y;d.gray=white?200:60;tick();
 }d.pixel_valid=0;d.sof=0;d.eof=0;ticks(100);}
void frames(int n,int m,int f,int k=7){while(k--)frame(n,m,f);}

void corner(int dir,int by,bool finite=false){for(int y=0;y<240;y++)for(int x=0;x<320;x++){
 bool bar=dir>0 ? x>=144 && (!finite || x<=274) : x<=176 && (!finite || x>=46);
 if(dir==0)bar=!finite || (x>=46 && x<=274);
 bool white=(y>=by && x>=144&&x<=176) || (y>=by-10&&y<=by+10 && bar);
 d.pixel_valid=1;d.sof=x==0&&y==0;d.eof=x==319&&y==239;d.x=x;d.y=y;d.gray=white?200:60;tick();
 }d.pixel_valid=0;d.sof=0;d.eof=0;ticks(100);}
void dropout(int dir, bool far_missing, bool mid_missing){
 for(int y=0;y<240;y++)for(int x=0;x<320;x++){
  int center=160+dir*(y<120 ? 93+(120-y)/2 : 93-(y-120)/4);
  bool blank=(far_missing && y>=58 && y<=62) || (mid_missing && y>=118 && y<=122);
  d.pixel_valid=1;d.sof=x==0&&y==0;d.eof=x==319&&y==239;d.x=x;d.y=y;
  d.gray=!blank && x>=center-15 && x<=center+15 ? 200:60;tick();
 }d.pixel_valid=0;d.sof=0;d.eof=0;ticks(100);
}
struct Edges { int left; int right; };
void skewed_stripe(int dir, Edges far, Edges mid, Edges near){
 for(int y=0;y<240;y++)for(int x=0;x<320;x++){
  Edges from=y<120 ? far : mid, to=y<120 ? mid : near;
  int row=std::clamp(y-(y<120 ? 60 : 120),0,60);
  int left=from.left+(to.left-from.left)*row/60;
  int right=from.right+(to.right-from.right)*row/60;
  int image_x=dir<0 ? x : 319-x;
  d.pixel_valid=1;d.sof=x==0&&y==0;d.eof=x==319&&y==239;d.x=x;d.y=y;
  d.gray=image_x>=left && image_x<=right ? 200:60;tick();
 }d.pixel_valid=0;d.sof=0;d.eof=0;ticks(100);
}
int main(){try{for(int mode:{0,1})for(int dir:{-1,1}){
 reset(mode);frames(160,160,160);ck(l()==80&&rr()==80,"straight");
 frames(210,210,210);ck(l()>rr(),"right lateral");frames(110,110,110);ck(l()<rr(),"left lateral");
 frames(160,160,160);for(int i=0;i<6;i++)corner(dir,120);ck(l()>0&&rr()>0,"approach stem");
 corner(dir,180);frame(-1,-1,-1);frame(-1,-1,-1);ck(dir*l()>0&&dir*rr()<0,"directed pivot after approach");
 frame(-1,-1,-1);ck(!d.inhibited,"fresh blank allowed");
 frames(160,160,160,5);ck(l()==80&&rr()==80,"reacquire 3 frames");
 frame(-1,-1,-1);ck(d.inhibited&&l()==0,"end stops");
 reset(mode);frames(160,160,160);corner(dir,120);corner(dir,120);corner(dir,180);frames(-1,-1,-1,30);ck(d.inhibited&&l()==0,"corner timeout");
 frames(160,160,160,7);ck(!d.inhibited,"timeout recovery");
 d.stop_event=1;tick();ck(l()==0&&rr()==0,"estop");
 reset(mode);frames(160,160,160);for(int i=0;i<6;i++)corner(dir,120);corner(dir,180);frames(-1,-1,-1,2);
 d.frame_abort=1;tick();d.frame_abort=0;ticks(100);
 ck(d.inhibited && d.hard_inhibited && l()==0 && rr()==0,"bad frame hard stop persists until a new frame");
 reset(mode);frames(160,160,160);for(int i=0;i<8;i++)corner(0,120);ck(d.inhibited && l()==0 && rr()==0,"ambiguous T must not choose turn");
 reset(mode);frames(160,160,160);ticks(200010);ck(d.inhibited && d.hard_inhibited,"stale stop");

 reset(mode);frames(160,160,160);
 for(int i=0;i<4;i++)frame(160,160+68*dir,160+121*dir);
 ck(!d.corner_active && !d.inhibited && dir*(l()-rr())>0,"visible slanted stripe steers without a blind corner");
 for(int i=0;i<3;i++)dropout(dir,false,true);
 ck(d.row_valid==5 && !d.inhibited && dir*(l()-rr())>0,"near and far track despite middle dropout");
 dropout(dir,true,true);
 ck(d.row_valid==4 && !d.inhibited && l()*rr()==0 && dir*(l()-rr())>0,"one visible edge arrests the inner wheel");
 for(int i=0;i<6;i++)dropout(dir,true,true);
 ck(d.inhibited && l()==0 && rr()==0,"persistent edge cannot drive indefinitely");
 frames(160,160,160);
 dropout(dir,true,true);
 ck(d.inhibited && l()==0 && rr()==0,"single row without prior directed aim stops");
 frames(160,160,160);
 frames(160,160+68*dir,160+121*dir,3);
 frame(-1,-1,-1);
 ck(d.inhibited && !d.hard_inhibited && l()==0 && rr()==0,"visible oblique turn never bridges blank");

 // A bar can cross the far/mid row in one camera frame at cruising speed.
 // Capture its stem now, but still require the near-row event before pivot.
 reset(mode);frames(160,160,160);corner(dir,120,true);
 ck(d.corner_active && l()>0 && rr()>0,"one coherent side bar captures stem without pivot");
 corner(dir,180,true);frames(-1,-1,-1,2);
 ck(d.corner_active && dir*l()>0 && dir*rr()<0,"later same-side near bar confirms transient corner");
 reset(mode);frames(160,160,160);corner(dir,120,true);frames(160,160,160,3);
 ck(!d.corner_active && !d.inhibited,"transient bar followed by a straight line cancels without turning");

 reset(mode);frames(160,160,160);
 corner(dir,120,true);corner(dir,120,true);
 ck(d.corner_active,"single-sided bar fully inside image can arm");
 corner(dir,180,true);frames(-1,-1,-1,2);
 ck(!d.inhibited && dir*l()>0 && dir*rr()<0,"finite branch enters directed pivot");
 frames(160,160,160,5);ck(l()==80&&rr()==80,"finite branch reacquires");
 d.sensor_required=1;tick();ck(d.hard_inhibited && d.inhibited && d.nav_state==4,"missing required sonar is a hard stop");
 d.distance_sample=1;d.distance_valid=1;d.distance_mm=600;ticks(3);d.distance_sample=0;frames(160,160,160);
 ck(!d.hard_inhibited && !d.inhibited,"clear sonar samples permit recovery");
 d.distance_sample=1;d.distance_mm=100;tick();d.distance_sample=0;
 ck(d.hard_inhibited && d.inhibited && d.nav_state==5,"obstacle is a hard stop");
 reset(mode);frames(160,160,160);
 for(int i=0;i<4;i++)corner(0,120,true);
 ck(d.inhibited && !d.corner_active && l()==0 && rr()==0,"finite T cannot arm");

 // Row boundaries from the 60-degree skewed Ed approach. The wide far
 // branch shrinks against the edge before the near row can see the branch.
 reset(mode);frames(160,160,160);
 skewed_stripe(dir,{42,160},{95,169},{90,177});
 skewed_stripe(dir,{0,128},{89,162},{82,170});
 ck(d.corner_active,"skewed 60-degree branch arms");
 skewed_stripe(dir,{-43,75},{83,157},{77,164});
 skewed_stripe(dir,{-90,28},{44,155},{74,161});
 ck(d.row_valid==7 && d.corner_active,"clipped three-row continuation does not clear turn");
 skewed_stripe(dir,{-100,-40},{-1,151},{74,161});
 skewed_stripe(dir,{-100,-40},{-1,112},{74,161});
 skewed_stripe(dir,{-100,-40},{-1,59},{13,162});
 frames(-1,-1,-1,2);
 ck(d.corner_active && dir*l()>0 && dir*rr()<0,"skewed branch reaches near trigger and pivots");

 reset(mode);frames(160,160,160);
 corner(dir,120,true);corner(dir,120,true);
 ck(d.corner_active,"branch arms before clear check");
 frames(160,160,160,2);
 ck(d.corner_active,"only one centred frame since far-row exposure recovered");
 frame(160,160,160);
 ck(!d.corner_active && !d.inhibited && l()==80 && rr()==80,"two centred unobstructed frames cancel pending turn");
 }std::cout<<"PASS PROFILE6 mirrored pixel corners, skewed 60-degree continuation, visible slants, bounded one-row recovery, L/T, timeout, bad/stale frames and e-stop\n";
 }catch(std::exception&e){std::cerr<<e.what()<<" L="<<l()<<" R="<<rr()<<"\n";return 1;}}

