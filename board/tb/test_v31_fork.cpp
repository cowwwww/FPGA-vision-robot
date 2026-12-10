#include "Vmission_vision.h"
#include <fstream>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <vector>
Vmission_vision d;
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}
void ck(bool b,const char* s){if(!b)throw std::runtime_error(s);}
int gray(unsigned rgb){return (((rgb>>11)&31)*77+((rgb>>6)&31)*150+(rgb&31)*29)>>5;}
void reset(){d.reset=1;d.pixel_valid=d.sof=d.eof=d.frame_abort=0;tick();tick();d.reset=0;}
void frame(const std::function<int(int,int)>& image,int threshold){
 d.thresholds=threshold*0x010101;d.rgb565=0;d.pixel_valid=1;
 for(int y=0;y<240;y++)for(int x=0;x<320;x++){
  d.x=x;d.y=y;d.sof=x==0&&y==0;d.eof=x==319&&y==239;d.gray=image(x,y);tick();
 }
 d.pixel_valid=d.sof=d.eof=0;ck(d.good&&d.result_valid,"complete frame");
}
int main(){try{
 std::ifstream f("board/tb/v31_blue_floor.hex");std::vector<unsigned> p;unsigned v;
 while(f>>std::hex>>v)p.push_back(v);ck(p.size()==160*120,"actual fixture size");
 int frames=0;
 for(bool mirror:{false,true})for(int threshold:{128,170,208})for(int shift:{0,80}){
  reset();for(int n=0;n<3;n++){
   frame([&](int x,int y){if(y<shift)return 24;return gray(p[((y-shift)/2)*160+(mirror?319-x:x)/2]);},threshold);frames++;
   std::cout<<"actual fork mirror="<<mirror<<" threshold="<<threshold<<" translated_y="<<shift<<" frame="<<n<<" branches="<<int(d.branches)<<" near="<<int(d.junction_near)<<"\n";
   ck((d.branches&5)==5,"actual fork must expose BOTH exits");
   ck(bool(d.junction_near)==(shift==80),"merge proximity must match translation");
  }
 }
 for(bool mirror:{false,true})for(int cut:{0,1,2}){
  reset();for(int n=0;n<3;n++){
   frame([&](int x,int y){int xx=mirror?319-x:x;
    if((cut==0&&y<128&&xx<150)||(cut==1&&y<128&&xx>150)||(cut==2&&y>=132))return 24;
    return gray(p[(y/2)*160+xx/2]);},208);frames++;
   std::cout<<"actual negative mirror="<<mirror<<" cut="<<cut<<" branches="<<int(d.branches)<<" near="<<int(d.junction_near)<<"\n";
   ck((d.branches&5)!=5,"removed arm/stem cannot remain a fork");
  }
 }
 // Preserve historical independent two-stripe candidates, but no near merge;
 // diagonal one-arm, speckles and full white must not invent two exits.
 for(int mode=0;mode<4;mode++){
  reset();frame([=](int x,int y){
   if(mode==0)return (x>=80&&x<100)||(x>=220&&x<240)?255:24;
   if(mode==1)return x>=60+y/2&&x<80+y/2?255:24;
   if(mode==2)return x%8==0&&y%8==0?255:24;
   return 255;
  },208);frames++;std::cout<<"synthetic mode="<<mode<<" branches="<<int(d.branches)<<" near="<<int(d.junction_near)<<"\n";
  ck((mode==0?d.branches==5:(d.branches&5)!=5)&&!d.junction_near,"parallel/diagonal/speckles/fullwhite baseline");
 }
 d.frame_abort=1;tick();ck(!d.good&&d.branches==0&&!d.junction_near,"abort clears topology");
 std::cout<<"PASS V31 fork topology "<<frames<<" frames: actual RGB photo/mirror, simulated near translation, removed-arm/no-stem and floor negatives\n";
}catch(const std::exception& e){std::cerr<<"FAIL "<<e.what()<<"\n";return 1;}}
