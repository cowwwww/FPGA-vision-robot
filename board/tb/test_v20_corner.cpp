#include "Vrobust_line_top.h"
#include "verilated.h"
#include <iostream>
#include <stdexcept>
Vrobust_line_top d;
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}
void ticks(int n){while(n--)tick();}
int l(){return int16_t(d.motor_left);}int rr(){return int16_t(d.motor_right);}
void ck(bool v,const char*s){if(!v)throw std::runtime_error(s);}
void reset(int mode){d.arst=1;d.bypass=mode;d.threshold=0;d.dark_line=0;d.stop_event=0;d.release_event=0;d.pixel_valid=0;d.sof=0;d.eof=0;d.frame_abort=0;ticks(8);d.arst=0;ticks(8);d.release_event=1;tick();d.release_event=0;}
void frame(int n,int m,int f){for(int y=0;y<240;y++)for(int x=0;x<320;x++){
 // Continuous slanted stripe, not disconnected row fixtures.
 int c=y<=120?f+(m-f)*(y-60)/60:m+(n-m)*(y-120)/60;
 bool white=n>=0&&x>=c-16&&x<=c+16;
 d.pixel_valid=1;d.sof=x==0&&y==0;d.eof=x==319&&y==239;d.x=x;d.y=y;d.gray=white?200:60;tick();
 }d.pixel_valid=0;d.sof=0;d.eof=0;ticks(100);}
void frames(int n,int m,int f,int k=7){while(k--)frame(n,m,f);}

void corner(int dir,int by){for(int y=0;y<240;y++)for(int x=0;x<320;x++){
 bool white=(y>=by && x>=144&&x<=176) || (y>=by-10&&y<=by+10 && (dir==0?true:(dir>0?x>=144:x<=176)));
 d.pixel_valid=1;d.sof=x==0&&y==0;d.eof=x==319&&y==239;d.x=x;d.y=y;d.gray=white?200:60;tick();
 }d.pixel_valid=0;d.sof=0;d.eof=0;ticks(100);}
int main(){try{for(int dir:{-1,1}){
 reset(1);frames(160,160,160);ck(l()==80&&rr()==80,"straight");
 frames(210,210,210);ck(l()>rr(),"right lateral");frames(110,110,110);ck(l()<rr(),"left lateral");
 frames(160,160,160);for(int i=0;i<6;i++)corner(dir,120);ck(l()>0&&rr()>0,"approach stem");
 corner(dir,180);frame(-1,-1,-1);frame(-1,-1,-1);ck(dir*l()>0&&dir*rr()<0,"directed pivot after approach");
 frame(-1,-1,-1);ck(!d.inhibited,"fresh blank allowed");
 frames(160,160,160,5);ck(l()==80&&rr()==80,"reacquire 3 frames");
 frame(-1,-1,-1);ck(d.inhibited&&l()==0,"end stops");
 reset(1);frames(160,160,160);corner(dir,120);corner(dir,120);corner(dir,180);frames(-1,-1,-1,30);ck(d.inhibited&&l()==0,"corner timeout");
 frames(160,160,160,7);ck(!d.inhibited,"timeout recovery");
 d.stop_event=1;tick();ck(l()==0&&rr()==0,"estop");
 reset(1);frames(160,160,160);for(int i=0;i<6;i++)corner(dir,120);corner(dir,180);frames(-1,-1,-1,2);
 d.frame_abort=1;tick();d.frame_abort=0;ticks(100);ck(d.inhibited&&l()==0&&rr()==0,"bad frame stops directed turn");
 reset(1);frames(160,160,160);for(int i=0;i<8;i++)corner(0,120);ck(d.inhibited && l()==0 && rr()==0,"ambiguous T must not choose turn");
 reset(1);frames(160,160,160);ticks(200010);ck(d.inhibited,"stale stop");
 }std::cout<<"PASS PROFILE6 true-pixel corners, lateral arcs, approach, blank pivot, reacquire, end, timeout, stop/stale\n";
 }catch(std::exception&e){std::cerr<<e.what()<<" L="<<l()<<" R="<<rr()<<"\n";return 1;}}

