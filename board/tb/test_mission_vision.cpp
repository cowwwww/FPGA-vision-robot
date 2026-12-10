#include "Vmission_vision.h"
#include "verilated.h"
#include <iostream>
#include <stdexcept>
#include <fstream>
#include <vector>
Vmission_vision d;
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}
void check(bool ok,const char* s){if(!ok)throw std::runtime_error(s);}
void frame(int mode){
 d.pixel_valid=1;d.thresholds=0xd0d0d0;
 for(int y=0;y<240;y++)for(int x=0;x<320;x++){
  d.x=x;d.y=y;d.sof=x==0&&y==0;d.eof=x==319&&y==239;
  bool patch=x>=120&&x<180&&y>=80&&y<120;
  d.rgb565=patch ? (mode==0?0xf800:mode==1?0xffff:mode==2?0xffe0:0x07e0):0;
  if(mode==4)d.rgb565=(x==150&&y==100)?0xf800:0;
  if(mode==7){d.thresholds=0xd08080;d.gray=y<150 ? (x<70||x>250?180:40):(x>=150&&x<=170?255:180);tick();continue;}
  if(mode>=15){
   bool tape=false;
   if(mode==15)tape=(x>=150&&x<=170&&y>=120)||(x<=170&&y>=110&&y<=130);
   if(mode==16)tape=(x>=150&&x<=170&&y>=120)||(x>=150&&y>=110&&y<=130);
   if(mode==17)tape=(x>=150&&x<=170)||(x%3!=0);
   if(mode==18)tape=(x>=70+y/2&&x<=90+y/2);
   if(mode==19)tape=(x>=140&&x<=160&&y>=60)||(x>=10&&x<=150&&y>=50&&y<=70);
   if(mode==20)tape=(x>=160&&x<=180&&y>=60)||(x>=170&&x<=310&&y>=50&&y<=70);
   if(mode==21)tape=(x>=150&&x<=170)||(y>=30&&y<=50);
   if(mode==22)tape=(x>=150&&x<=170&&y>=40)||(y>=30&&y<=50);
   d.gray=tape?255:40;d.rgb565=0;tick();continue;
  }
  if(mode>=8){
   d.rgb565=0;d.gray=(x>=150&&x<=170)?255:180;
   if(mode==8){d.thresholds=0xd0ffd0;if(y==120)d.gray=255;}
   if(mode==9){d.thresholds=0xffd0d0;if(y==220)d.gray=255;}
   if(mode==10){d.thresholds=0xffffff;d.gray=255;}
   if(mode==12){d.thresholds=0xd0d0ff;if(y==60)d.gray=255;}
   if(mode==13){d.thresholds=0xd0ffd0;if(y<110)d.gray=180;if(y>=110 && y<=130)d.gray=255;}
   if(mode==14){d.thresholds=0xffffff;if(y==220)d.gray=255;}
   tick();continue;
  }
  d.gray=mode==6 ? 255:(x>=150&&x<=170)||(mode==5&&x>=50&&x<=70)?255:180;tick();
 }
 d.pixel_valid=0;d.sof=0;d.eof=0;
 check(d.result_valid&&d.good,"complete frame result");
}
void real_ground(const char* path="board/tb/v28_ground_gray.bin",unsigned thresholds=0x9c9d9d,int branches=0){
 std::ifstream f(path,std::ios::binary);
 std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(f)),{});
 check(bytes.size()==76848,"real grey capture size");
 for(int repeat=0;repeat<8;repeat++){
  d.thresholds=thresholds;d.pixel_valid=1;d.rgb565=0;
  for(int y=0;y<240;y++)for(int x=0;x<320;x++){
   d.x=x;d.y=y;d.sof=x==0&&y==0;d.eof=x==319&&y==239;
   d.gray=bytes[46+y*320+x];tick();
  }
  d.pixel_valid=0;d.sof=0;d.eof=0;
  std::cout<<path<<" repeat="<<repeat<<" branches="<<int(d.branches)<<" near="<<int(d.junction_near)<<"\n";
  check(d.good && d.branches==branches && !d.junction_near,"real ground topology must match");
 }
}
int main(int argc,char**argv){Verilated::commandArgs(argc,argv);try{
 d.reset=1;tick();d.reset=0;d.frame_abort=0;
 frame(0);check(d.red_target,"red rectangle");
 for(int mode:{1,2,3,4}){frame(mode);check(!d.red_target,"reject white yellow green and red noise");}
 frame(6);check(d.branches==0,"flat saturated floor is not a junction");
 frame(7);check(d.branches==0,"grey floor beside a dark obstacle is not a branch");
 frame(5);check(d.branches==3,"left and straight candidates");
 for(int i=0;i<8;++i){frame(8);check(d.branches==7,"filled 320px middle row stays a junction even with its threshold255");}
 for(int i=0;i<5;++i){frame(9);check(d.junction_near,"filled bottom stripe remains visible using adjacent threshold");}
 frame(0);check(!d.junction_near,"bottom stripe disappearance is reported");
 frame(14);check(d.junction_near,"all thresholds255 use independent wide-row fallback");
 frame(10);check(d.branches==0&&!d.junction_near,"entire saturated floor cannot be a transverse stripe");
 frame(7);check(d.branches==0&&!d.junction_near,"dark occluder cannot turn gray floor into a white branch");
 frame(12);check(d.branches==5,"far transverse bar must not invent a straight continuation");
 frame(13);check(d.branches==5,"T junction without white stripe above bar has no straight exit");
 frame(15);check(d.branches==1,"left L is one exit");
 frame(16);check(d.branches==4,"right L is one exit");
 frame(17);check(d.branches==0 && !d.junction_near,"dense disconnected white speckles are not a crossbar");
 frame(18);check(d.branches==0,"diagonal single line is not a fork");
 frame(19);check(d.branches==1,"narrow left L must not count bar centre as straight");
 frame(20);check(d.branches==4,"narrow right L must not count bar centre as straight");
 frame(21);check(d.branches==7,"early X retains straight above the bar");
 frame(22);check(d.branches==5,"early T has no invented forward exit");
 real_ground();
 real_ground("board/tb/v29_junction_gray.bin",0x9d6192,5);
 d.frame_abort=1;tick();check(d.result_valid&&!d.good&&!d.red_target&&d.branches==0&&!d.junction_near,"abort clears evidence");
 std::cout<<"PASS V29 wide/narrow mirrored L bends, speckles, diagonal, real straight and sloped T ground replay; mission vision: red card, colour rejection, noise, branch candidates, abort\n";
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
