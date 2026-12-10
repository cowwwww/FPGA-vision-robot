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
  bool stripe=c>=0&&x>=c-8&&x<=c+8;
  if(ambiguous&&x>=30&&x<=45)stripe=true;
  d.pixel_valid=1;d.sof=x==0&&y==0;d.eof=x==319&&y==239;d.x=x;d.y=y;d.gray=stripe?180:70;tick();
 }d.pixel_valid=0;d.sof=0;d.eof=0;ticks(100);
}
void acquire(int n,int m){reset();for(int i=0;i<6;i++)frame(n,m);ck(!d.inhibited,"valid dim stripe must acquire with automatic threshold");}
int main(int argc,char**argv){Verilated::commandArgs(argc,argv);try{
 acquire(160,160);ck(left()==96&&right()==96,"center straight reduced speed");
 acquire(159,159);ck(left()==96&&right()==96,"other middle pixel also drives straight");
 acquire(190,190);ck(left()>right()&&right()>=0,"right stripe -> right turn, no reversing");ck(left()+right()<192,"offset reduces forward speed");
 acquire(130,130);ck(right()>left()&&left()>=0,"left stripe -> left turn");
 acquire(160,190);ck(left()>right(),"middle row anticipates right turn before near error");
 acquire(-1,180);ck(left()>right(),"middle row fallback with missing near row");
 acquire(180,-1);ck(left()>right(),"near row alone remains usable");
 acquire(280,280);ck(right()==0&&left()>0,"large deviation stops inner wheel");
 acquire(160,160);frame(-1,-1);ck(d.inhibited,"all line loss stops");
 acquire(160,160);frame(160,160,true);ck(d.inhibited,"ambiguous rows stop");
 acquire(160,160);d.stop_event=1;tick();ck(d.inhibited&&left()==0&&right()==0,"stop preserved");
 acquire(160,160);d.frame_abort=1;tick();d.frame_abort=0;ticks(30);ck(d.inhibited,"camera abort stops");
 acquire(160,160);ticks(5000100);ck(d.inhibited,"stale camera stops");
 std::cout<<"PASS V11 follow: dim line, offsets, preview, fallback, slowdown, nonreverse, ambiguity/loss/abort/stale/stop\n";
 }catch(const std::exception&e){std::cerr<<"FAIL "<<e.what()<<" L="<<left()<<" R="<<right()<<"\n";return 1;}}
