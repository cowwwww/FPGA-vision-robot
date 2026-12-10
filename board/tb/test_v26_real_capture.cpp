#include "Vv25_colour_chain_top.h"
#include <fstream>
#include <iostream>
#include <vector>
#include <cstdlib>
Vv25_colour_chain_top d;
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}
int main(int argc,char**argv){
 if(argc!=3 && argc!=4)return 2;
 std::ifstream f(argv[1]);std::vector<unsigned> p;unsigned v;
 while(f>>std::hex>>v)p.push_back(v);
 if(p.size()!=19200){std::cerr<<"bad frame size\n";return 2;}
 int expected=std::atoi(argv[2]);
 d.reset=1;tick();d.reset=0;
 for(int temperature=0;temperature<(argc==4?1:3);temperature++)for(int scale:{100,80,60}){
  for(int y=0;y<240;y++)for(int x=0;x<320;x++){
   unsigned rgb=p[(y/2)*160+x/2];
   unsigned r=((rgb>>11)&31)*scale/100,g=((rgb>>5)&63)*scale/100,b=(rgb&31)*scale/100;
   r=r*(temperature==1?120:temperature==2?80:100)/100;
   b=b*(temperature==1?80:temperature==2?120:100)/100;
   if(r>31)r=31;if(b>31)b=31;
   d.valid_in=1;d.sof_in=x==0&&y==0;d.eof_in=x==319&&y==239;d.x_in=x;d.y_in=y;
   d.rgb_in=(r<<11)|(g<<5)|b;d.gray_in=(r*77+(g>>1)*150+b*29)>>5;tick();
  }
  d.valid_in=0;d.sof_in=0;d.eof_in=0;for(int i=0;i<3;i++)tick();
  std::cout<<argv[1]<<" temperature="<<temperature<<" scale="<<scale<<" card="<<int(d.card)<<" red="<<int(d.red_target)<<" expected="<<expected<<"\n";
  if((expected!=8 && int(d.card)!=expected)||bool(d.red_target)!=(expected==8))return 1;
 }
 std::cout<<(argc==4?"PASS real RGB capture at original, 80%, 60% brightness; neutral gains\n":"PASS real RGB capture at original, 80%, 60% brightness; neutral/warm/cool gains\n");
}
