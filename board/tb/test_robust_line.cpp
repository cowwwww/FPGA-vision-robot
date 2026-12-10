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
 reset();frame(180,255,0);check(d.row_valid==0&&d.inhibited,"auto must warm up while stopped");
 acquire(180,255);check(d.row_valid==7&&!d.inhibited&&d.nav_state==2,"gray auto acquisition");
 check(d.motor_left==154&&d.motor_right==154,"straight speed 154 -> 0.120 m/s");
 acquire(225,255);check(d.row_valid==7&&!d.inhibited,"bright floor adaptation");
 acquire(180,210,8);check(d.row_valid==7,"isolated glare must not raise adaptive threshold above line");
 acquire(90,180);check(d.row_valid==7&&!d.inhibited,"dim white below old threshold");
 acquire(180,230,12);check(d.row_valid==7&&!d.inhibited,"motion-blurred stripe with two-level edge steps");
 acquire(0,255);check(d.row_valid==7,"black floor");
 acquire(180,255,7);check(d.row_valid==7,"per-row illumination adaptation");
 // Review regression: V5 changed ONLY the automatic mean window. Manual
 // threshold border tests below cannot validate that change.
 for(int border : {5,6}) {
  for(int floor : {0,90,180,225}) {
   reset();acquire(floor,255,border);
   check(d.row_valid==7&&!d.inhibited,"automatic border acquisition outside mean window");
   for(int r=0;r<3;r++) {
    check(((d.counts>>(9*r))&511)==20,"automatic border count");
    check(((d.centroids>>(9*r))&511)==(border==5?309:9),"automatic border centroid");
   }
   frame(floor,255,0,border,true);
   check(d.row_valid==7,"automatic border with pixel stalls");
   acquire(245,255,border);
   check(d.row_valid==0&&d.inhibited,"automatic low-contrast border rejected");
  }
 }
 reset();acquire(180,255);
 frame(180,255,208,1,true);check(d.row_valid==7,"reject isolated bright specks with pixel stalls");
 check((d.counts&511)==21&&(d.centroids&511)==160,"noise must not bias centroid");
 frame(180,255,208,2);check(d.row_valid==7&&(d.counts&511)==19,"bridge two-pixel gap");
 frame(180,255,208,9);check(d.row_valid==3&&d.inhibited,"advanced mode needs the near row");
 acquire(180,255);
 frame(180,255,208,10);check(d.row_valid==6&&!d.inhibited&&d.motor_left==154&&d.motor_right==154,"advanced fallback excludes missing far centroid from speed and steering");
 frame(180,255,208,11);check(d.inhibited,"ambiguous far row cannot use fallback");
 frame(180,255,208,4);check(d.row_valid==0&&d.junction==7&&d.inhibited,"two lines remain ambiguous");
 frame(180,255,208,5);check(d.row_valid==7&&(d.counts&511)==20&&(d.centroids&511)==309,"flush right edge run");
 frame(180,255,208,6);check(d.row_valid==7&&(d.counts&511)==20&&(d.centroids&511)==9,"left edge run");
 frame(180,255,208,3);check(d.row_valid==0&&d.inhibited,"line loss immediate stop");
 acquire(180,255);check(!d.inhibited,"line recovery");
 frame(255,255,0,3);check(d.row_valid==0&&d.inhibited,"saturation stop");
 acquire(245,255);check(d.row_valid==0&&d.inhibited,"low contrast automatic rejection");
 frame(245,255,248);check(d.row_valid==7,"manual threshold override");
 frame(180,255,208,0,false,true);check(!d.frame_good&&d.row_valid==0&&d.inhibited,"malformed frame rejection");
 acquire(180,255);d.stop_event=1;tick();check(d.inhibited&&d.motor_left==0&&d.motor_right==0,"emergency stop overrides auto");
 d.stop_event=0;d.release_event=1;tick();d.release_event=0;
 frame(180,255,0);check(d.inhibited,"recovery requires consecutive frames");
 acquire(180,255);check(!d.inhibited,"restart after recovery");
 // R9 bypass (SW0=1): plain threshold (208 when SW3:1 selects auto), plain runs,
 // near row only, no fallback. The rest of the robot keeps running.
 d.bypass=1;acquire(180,255);check(d.row_valid==7&&!d.inhibited&&d.nav_state==1&&d.motor_left==154,"bypass still follows a clear line");
 frame(180,255,0,9);check(d.row_valid==3&&d.inhibited,"bypass has no middle-row fallback");
 acquire(180,255);acquire(90,180);check(d.row_valid==0&&d.inhibited,"bypass loses dim-line adaptation");
 frame(180,255,0,1);check(d.row_valid==0&&d.junction==7,"bypass loses speck rejection");
 d.bypass=0;acquire(90,180);check(d.row_valid==7&&!d.inhibited&&d.nav_state==2,"SW0 off restores robust detection");
 d.frame_abort=1;tick();d.frame_abort=0;ticks(20);check(d.inhibited&&!d.frame_good,"abort must stop");
 frame(180,255,0);check(d.row_valid==0,"abort must invalidate adaptation history");
 reset();d.dark_line=1;frame(220,20,96);check(d.row_valid==7,"dark line compatibility");
 std::cout<<"PASS robust line: automatic exposure, per-row lighting, noise, gaps, borders, ambiguity, loss, abort, malformed frames, safety recovery, 0.120 m/s straight command and SW0 bypass to the plain loop\n";
 }catch(const std::exception&e){std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}}
