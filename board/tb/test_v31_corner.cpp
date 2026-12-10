#include "Vv31_corner_top.h"
#include "verilated.h"
#include <algorithm>
#include <iostream>
#include <stdexcept>
Vv31_corner_top d;
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}
void ticks(int n){while(n--)tick();}
int l(){return int16_t(d.motor_left);}int rr(){return int16_t(d.motor_right);}
void ck(bool v,const char*s){if(!v)throw std::runtime_error(s);}
void reset(int mode){d.card_driving=0;d.arst=1;d.bypass=mode;d.threshold=0;d.dark_line=0;d.stop_event=0;d.release_event=0;d.pixel_valid=0;d.sof=0;d.eof=0;d.frame_abort=0;d.sensor_required=0;d.distance_sample=0;d.distance_valid=0;d.distance_mm=0;ticks(8);d.arst=0;ticks(8);d.release_event=1;tick();d.release_event=0;}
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

void arm(int mode,int dir){
 reset(mode);frames(160,160,160);corner(dir,120,true);corner(dir,180,true);frames(-1,-1,-1,3);
 ck(d.corner_active && d.phase==2 && dir*l()>0 && dir*rr()<0,"arm directed pivot");
}
void capture(int mode,int dir){
 arm(mode,dir);frame(160+dir*50,160+dir*50,160+dir*50);if(d.phase==2)frame(160+dir*50,160+dir*50,160+dir*50);
 ck(d.corner_active && d.phase==3 && l()==0 && rr()==0,"incoming-side coherent capture brakes before centre");
}
int main(){try{for(int mode:{0,1})for(int dir:{-1,1}){
 capture(mode,dir);
 frame(160,160,160);ck(d.corner_active && d.phase==3 && l()==0 && rr()==0,"cannot release in settling interval");
 frame(160,160,160);ck(d.corner_active && d.phase==3 && l()==0 && rr()==0,"still settle before 200000 clocks");
 frame(160,160,160);ck(d.corner_active && d.phase==3 && !d.trim_active && l()==0,"first fresh centred confirmation holds brake");
 frame(160,160,160);ck(!d.corner_active && !d.inhibited && l()==80 && rr()==80,"second fresh stationary centre releases");
 capture(mode,dir);
 frames(160-dir*65,160-dir*65,160-dir*65,3);
 ck(d.phase==2 && d.trim_active && dir*l()<0 && dir*rr()>0,"settled overshoot gets opposite short trim");
 ticks(80010);ck(d.phase==3 && !d.trim_active && l()==0 && rr()==0,"trim ends on bounded timer without another frame");
 frames(160,160,160,4);ck(!d.corner_active && !d.inhibited,"trim can settle and hand over");
 capture(mode,dir);ticks(200010);ck(d.hard_inhibited && !d.corner_active && !d.trim_active && l()==0 && rr()==0,"stale frames stop and clear settle");
 capture(mode,dir);d.stop_event=1;tick();ck(d.hard_inhibited && !d.corner_active && !d.trim_active && l()==0,"estop clears settle");
 capture(mode,dir);d.card_driving=1;tick();ck(!d.corner_active && d.phase==0 && !d.trim_active && d.capture_age==0,"card ownership clears settle transaction");
 capture(mode,dir);frames(160+dir*65,160+dir*65,160+dir*65,24);ck(!d.corner_active && d.locked && l()==0,"settle trim cannot extend original pivot deadline");
 reset(mode);frames(160,160,160);corner(dir,120,true);corner(0,180,true);corner(0,180,true);
 ck(!d.corner_active && d.inhibited && l()==0 && rr()==0,"genuine T cancels provisional corner");
 // Negative: losing an already-captured exit cannot authorize a blind turn.
 for(int junction:{0,1}){
  capture(mode,dir);
  for(int k=0;k<25;k++){
   if(junction)corner(0,120,true);else frame(-1,-1,-1);
   ck(l()==0 && rr()==0 && !d.trim_active,"lost exit or junction after capture remains braked at every frame");
   if(d.corner_active)ck(d.phase==3,"lost exit never resumes phase2 blind pivot");
  }
  ck(!d.corner_active && d.locked && d.inhibited,"lost captured exit reaches original deadline locked stop");
 }
 // Centred but still moving >8px per camera frame must not hand over or trim.
 capture(mode,dir);frame(140,140,140);frame(160,160,160);
 for(int k=0;k<8;k++){
  int c=k%2?160:140;frame(c,c,c);
  ck(d.corner_active && d.phase==3 && !d.trim_active && l()==0 && rr()==0,"moving centred frames cannot release or trim");
 }
 frames(160,160,160,3);ck(!d.corner_active && !d.inhibited,"stationary fresh frames can release after movement stops");
 }std::cout<<"PASS V31 mirrored settled capture, fresh stationary confirmation, bounded trim/deadline, stale/estop/card clearing, T cancellation, captured-exit loss/junction brake-to-deadline\n";
 }catch(std::exception&e){std::cerr<<e.what()<<" phase="<<int(d.phase)<<" active="<<int(d.corner_active)<<" age="<<d.capture_age<<" L="<<l()<<" R="<<rr()<<"\n";return 1;}}
