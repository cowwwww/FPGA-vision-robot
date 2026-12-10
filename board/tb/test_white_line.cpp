#include "Vline_detector.h"
#include "verilated.h"
#include <stdexcept>
#include <iostream>
Vline_detector d;
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}
void check(bool b,const char* m){if(!b)throw std::runtime_error(m);}
void frame(int bg,int line,int threshold,bool dark,bool present=true,bool split=false){
 d.threshold=threshold;d.dark_line=dark;d.pixel_valid=1;
 for(int y=0;y<240;y++)for(int x=0;x<320;x++){
  d.x=x;d.y=y;d.sof=x==0&&y==0;d.eof=x==319&&y==239;
  d.gray=present&&((x>=150&&x<170)||(split&&x>=200&&x<210))?line:bg;tick();
 }
 d.pixel_valid=0;d.sof=0;d.eof=0;
 bool done=false;for(int i=0;i<100;i++){tick();if(d.feature_valid){done=true;break;}}
 check(done&&d.frame_good,"missing valid frame result");
}
int main(int argc,char**argv){Verilated::commandArgs(argc,argv);try{
 d.reset=1;tick();d.reset=0;
 frame(180,255,96,false);check(d.row_valid==0&&d.junction==7,"reproduce gray floor failure");
 frame(180,255,208,false);check(d.row_valid==7&&d.junction==0,"white on gray");
 check((d.centroids&511)==159&&((d.counts>>18)&511)==20,"centroid and width");
 frame(220,255,224,false);check(d.row_valid==7,"bright gray tuning");
 frame(245,255,248,false);check(d.row_valid==7,"very bright gray tuning");
 frame(10,255,208,false);check(d.row_valid==7,"black floor regression");
 frame(180,255,208,false,false);check(d.row_valid==0,"no line must stop");
 frame(255,255,208,false,false);check(d.row_valid==0,"overexposure must stop");
 frame(180,255,208,false,true,true);check(d.row_valid==0&&d.junction==7,"ambiguous runs must stop");
 frame(220,20,96,true);check(d.row_valid==7,"dark line regression");
 std::cout<<"PASS: gray/bright gray/black floor, centroid, absent line, saturation, ambiguity, dark line\n";
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
