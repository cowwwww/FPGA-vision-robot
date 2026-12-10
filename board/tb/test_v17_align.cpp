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
int main(){try{for(int mode=0;mode<2;mode++){
 reset(mode);frames(160,160,160);ck(l()==100&&rr()==100,"centred vertical cruise");
 frames(100,160,220);ck(l()==180&&rr()==-180,"diagonal through centre: align without advancing");
 frames(140,160,180);ck(l()+rr()==0,"alignment hysteresis prevents premature forward motion");
 frames(160,160,160);ck(l()==100&&rr()==100,"stable alignment resumes cruise");
 frames(220,160,100);ck(l()==-180&&rr()==180,"mirror diagonal aligns left");
 frames(160,160,160);frames(206,200,192);ck(l()>rr()&&l()+rr()==160,"parallel lateral offset converges with slow right arc");
 frames(160,160,160);frames(114,120,128);ck(rr()>l()&&l()+rr()==160,"mirror parallel offset converges left");
 frames(160,160,160);frames(250,250,250);ck(l()==180&&rr()==-180,"large off-centre stripe first aims toward line");
 frames(-1,-1,-1,1);ck(d.inhibited&&l()==0&&rr()==0,"loss stops immediately");
 frames(160,160,160);d.stop_event=1;tick();ck(l()==0&&rr()==0,"stop wins");
 reset(mode);frames(160,160,160);ticks(5000100);ck(d.inhibited&&l()==0&&rr()==0,"stale frame stops");
 }std::cout<<"PASS V17 continuous diagonals, alignment hysteresis, lateral arcs, cruise, loss, stop, stale, both modes\n";
 }catch(std::exception&e){std::cerr<<e.what()<<" L="<<l()<<" R="<<rr()<<"\n";return 1;}}
