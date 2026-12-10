#include "Vrobust_line_top.h"
#include "verilated.h"
#include <iostream>
#include <stdexcept>
Vrobust_line_top d;
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}
void ticks(int n){while(n--)tick();}
void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
// V5: robust detection is the group's stage, active with bypass=0 (SW0 off).
void reset(){d.bypass=0;d.arst=1;d.pixel_valid=0;d.sof=0;d.eof=0;d.frame_abort=0;d.stop_event=0;d.release_event=0;d.dark_line=0;ticks(8);d.arst=0;ticks(8);d.release_event=1;tick();d.release_event=0;}
// mode 0 stripe, 1 isolated noise, 2 two-pixel hole, 3 no line,
// 4 two real stripes, 5 right border, 6 left border, 7 row-dependent lighting.
void frame(int bg,int bright,int threshold,int mode=0,bool gaps=false,bool malformed=false){
 d.threshold=threshold;d.pixel_valid=1;
 for(int y=0;y<240;y++)for(int x=0;x<320;x++){
  d.x=x;d.y=y;d.sof=x==0&&y==0;d.eof=x==319&&y==239;
  bool line=x>=150&&x<=170;
  if(mode==1)line=line||x==25||x==70;
  if(mode==2&&x>=159&&x<=160)line=false;
  if(mode==3 || (mode==9&&y>=160) || (mode==10&&y<100))line=false;
  if(mode==11&&y<100)line=line||(x>=220&&x<=230);
  if(mode==4)line=line||(x>=220&&x<=230);
  if(mode==5)line=x>=300;
  if(mode==6)line=x<20;
  int floor=mode==7?(y<100?110:y<160?180:225):bg;
  d.gray=(mode==8&&x==25)?255:(line?bright:floor);
  if(mode==12){int offset=x>160?x-160:160-x;int lift=50-2*offset;d.gray=180+(lift>0?lift:0);}
  if(malformed&&x==40&&y==50)d.x=41;
  tick();
  if(gaps&&x%17==0){d.pixel_valid=0;d.sof=0;d.eof=0;ticks(2);d.pixel_valid=1;}
 }
 d.pixel_valid=0;d.sof=0;d.eof=0;
 bool seen=false;for(int i=0;i<100;i++){tick();if(d.feature_valid)seen=true;}
 check(seen,"no feature result");
}
void acquire(int bg,int white,int mode=0){for(int i=0;i<5;i++)frame(bg,white,0,mode);}
int main(int argc,char**argv){Verilated::commandArgs(argc,argv);try{
 reset();acquire(180,255);check(!d.inhibited,"acquire line");
 frame(180,255,208,3);check(!d.inhibited&&d.nav_state==7,"one missing frame is held");
 frame(180,255,208,3);check(!d.inhibited&&d.nav_state==7,"two missing frames are held");
 frame(180,255,208,3);check(d.inhibited,"third missing frame stops");
 acquire(180,255);frame(180,255,208,4);
 check(d.junction==7&&d.inhibited&&d.motor_left==0,"multiple lines stop without hold");
 acquire(180,255);frame(180,255,208,11);
 check(d.junction==1&&d.inhibited,"ambiguous far row stops without fallback or hold");
 acquire(180,255);frame(180,255,208,10);
 check(!d.inhibited,"missing far row still uses fallback");
 d.bypass=1;acquire(180,255);frame(180,255,208,11);
 check(!d.inhibited&&d.nav_state==1,"bypass still uses only the near row");
 std::cout<<"PASS board hold: short loss, bounded stop, ambiguous lines, far-row fallback\n";
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
