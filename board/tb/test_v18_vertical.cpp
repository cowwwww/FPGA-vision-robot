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
 reset(mode);frames(160,160,160);ck(l()==80&&rr()==80,"vertical centre cruise");
 frames(110,110,110);ck(l()==80&&rr()==80,"vertical left stripe need not centre");
 frames(210,210,210);ck(l()==80&&rr()==80,"vertical right stripe need not centre");
 frames(100,160,220);ck(l()==180&&rr()==-180,"right diagonal aligns in place");
 frames(145,160,175);ck(l()+rr()==0,"hysteresis holds while tilted");
 frames(200,200,200);ck(l()==80&&rr()==80,"aligned off-centre resumes");
 frames(220,160,100);ck(l()==-180&&rr()==180,"left diagonal aligns in place");
 frames(160,160,160);frames(270,270,270);ck(l()>rr(),"right edge recovery");
 frames(160,160,160);frames(50,50,50);ck(rr()>l(),"left edge recovery");
 frames(-1,-1,-1,1);ck(d.inhibited&&l()==0&&rr()==0,"lost line stops");
 reset(mode);frames(160,160,160);d.stop_event=1;tick();ck(l()==0&&rr()==0,"estop");
 reset(mode);frames(160,160,160);ticks(5000100);ck(d.inhibited,"stale stop");
 }std::cout<<"PASS V18 image vertical, offset tolerance, diagonal alignment, edge recovery, safety, both modes\n";
 }catch(std::exception&e){std::cerr<<e.what()<<" L="<<l()<<" R="<<rr()<<"\n";return 1;}}
