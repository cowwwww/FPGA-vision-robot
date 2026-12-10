#include "Vrobust_line_top.h"
#include "verilated.h"
#include <stdexcept>
#include <iostream>
Vrobust_line_top d;
void ck(bool v,const char*s){if(!v)throw std::runtime_error(s);}
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}
void ticks(int n){while(n--)tick();}
int left(){return (int16_t)d.motor_left;} int right(){return (int16_t)d.motor_right;}
void reset(){d.arst=1;d.bypass=1;d.threshold=0;d.dark_line=0;d.stop_event=0;d.release_event=0;d.pixel_valid=0;d.sof=0;d.eof=0;d.frame_abort=0;ticks(8);d.arst=0;ticks(8);d.release_event=1;tick();d.release_event=0;}
void frame(int nearx,int midx,bool ambiguous=false){
 for(int y=0;y<240;y++)for(int x=0;x<320;x++){
  int c=y>=160?nearx:midx;
  bool stripe=c>=0&&x>=c-40&&x<=c+40;
  if(ambiguous&&x>=10&&x<=25)stripe=true;
  d.pixel_valid=1;d.sof=x==0&&y==0;d.eof=x==319&&y==239;d.x=x;d.y=y;d.gray=stripe?180:70;tick();
 }d.pixel_valid=0;d.sof=0;d.eof=0;ticks(100);
}
void acquire(int n,int m){reset();for(int i=0;i<6;i++)frame(n,m);ck(!d.inhibited,"valid dim stripe must acquire with automatic threshold");}
int main(int argc,char**argv){Verilated::commandArgs(argc,argv);try{
 acquire(160,160);ck(left()==120&&right()==120,"center speed");
 acquire(190,190);ck(left()>right(),"right offset correct");
 acquire(130,130);ck(right()>left(),"left offset correct");
 acquire(160,190);ck(left()>right()&&right()<0,"preview strong turn before near row shifts");
 acquire(160,130);ck(right()>left()&&left()<0,"mirrored preview turn");
 acquire(100,220);ck(left()>0&&right()<0,"bottom-left to top-right diagonal turns right");
 acquire(220,100);ck(right()>0&&left()<0,"bottom-right to top-left diagonal turns left");
 acquire(160,160);d.bypass=0;for(int i=0;i<6;i++)frame(160,190);ck(left()>right()&&right()<0,"same shape follower active in card mission mode");
 acquire(160,160);frame(215,215);ck(left()==180&&right()==-180,"enter pure pivot on large error");
 frame(200,200);ck(left()==180&&right()==-180,"hysteresis retains pivot at intermediate error");
 frame(180,180);ck(left()+right()>0,"exit pivot when line comes back toward center");
 acquire(160,160);frame(310,310);ck(left()>0&&right()<0,"right clipped pivot");ck(left()==-right(),"large turn is truly in-place");
 for(int i=0;i<6;i++)frame(160,160);ck(left()==120&&right()==120,"full edges restored");
 acquire(160,160);frame(10,10);ck(right()>0&&left()<0,"left clipped pivot");ck(left()==-right(),"mirrored in-place turn");
 acquire(160,160);frame(270,-1);ck(!d.inhibited&&left()>0&&right()<0,"visible near-edge section is usable briefly");
 for(int i=0;i<18;i++)frame(270,-1);ck(d.inhibited,"single row recovery expires");
 acquire(160,160);frame(160,-1);ck(d.inhibited,"centered near-only line end stops");
 acquire(160,160);frame(-1,-1);ck(d.inhibited&&left()==0&&right()==0,"complete loss stops");
 acquire(160,160);frame(160,160,true);ck(d.inhibited,"ambiguous rows stop");
 acquire(160,160);d.stop_event=1;tick();ck(d.inhibited&&left()==0&&right()==0,"estop wins even over pivot");
 acquire(160,160);d.frame_abort=1;tick();d.frame_abort=0;ticks(30);ck(d.inhibited,"bad frame stops");
 acquire(160,160);ticks(5000100);ck(d.inhibited,"stale camera stops");
 std::cout<<"PASS V14 shape preview, both operation modes, pivots, clipped/single-row recovery bounds, loss/abort/stale/estop\n";
 }catch(const std::exception&e){std::cerr<<"FAIL "<<e.what()<<" L="<<left()<<" R="<<right()<<"\n";return 1;}}
