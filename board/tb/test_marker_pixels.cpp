#include "Vmarker_pixels.h"
#include <stdexcept>
#include <iostream>
#include <algorithm>
#include <cmath>
Vmarker_pixels d;
void tick(){ d.clk=0;d.eval();d.clk=1;d.eval(); }
void check(bool ok,const char* msg){ if(!ok)throw std::runtime_error(msg); }
void sample(int slot,int rgb){
 d.rgb=rgb;d.slot=slot;d.teach=0;tick();d.teach=1;d.pixel_valid=1;
 d.x=0;d.y=0;d.sof=1;tick();d.sof=0;
 for(int y=112;y<128;y++)for(int x=152;x<168;x++){d.x=x;d.y=y;tick();}
 d.x=319;d.y=239;d.eof=1;tick();d.eof=0;d.pixel_valid=0;
}
int hsv_oracle(int r,int g,int b){
 int hi=std::max({r,g,b}),lo=std::min({r,g,b}),delta=hi-lo;
 if(hi<3 || delta<2)return 0;
 double sat=double(delta)/hi;
 if(sat+1e-9<0.25)return 0;
 double h=hi==r ? 60.0*(g-b)/delta:hi==g ? 120.0+60.0*(b-r)/delta:240.0+60.0*(r-g)/delta;
 if(h<0)h+=360;
 if((h<=15+1e-9 || h>=330-1e-9) && hi>=5 && sat+1e-9>=0.4)return 8;
 if(h>=35-1e-9 && h<=80+1e-9 && sat+1e-9>=0.4)return 4;
 if(h>80+1e-9 && h<=170+1e-9)return 2;
 if(h>=190-1e-9 && h<=270+1e-9)return 1;
 return 0;
}
int main(){try{
 d.reset=1;tick();d.reset=0;
 for(int r=0;r<32;r++)for(int g=0;g<32;g++)for(int b=0;b<32;b++){
  d.rgb=(r<<11)|(g<<6)|b;d.eval();check(d.label==hsv_oracle(r,g,b),"all 32768 RGB values vs independent floating-point HSV oracle");
 }
 int printed[]={0x11fc,0x1cc7,0xf6c4,0xe104};
 for(int i=0;i<4;i++){d.rgb=printed[i];d.eval();check(d.label==(1<<i),"printed colour");}
 sample(0,0x8410);check(d.learned==0,"reject grey calibration");
 // Real PDF colours, uniformly darkened and mixed with white highlights.
 int paper[4][3]={{21,61,224},{25,153,58},{242,216,32},{224,32,32}};
 for(int i=0;i<4;i++)for(int scale: {35,50,70,100})for(int white: {0,20,40}){
  int c[3];for(int j=0;j<3;j++)c[j]=(paper[i][j]*scale/100)*(100-white)/100+255*white/100;
  d.rgb=((c[0]>>3)<<11)|((c[1]>>2)<<5)|(c[2]>>3);d.eval();
  if(white==40 && ((scale==35 && i==1) || ((i==2 || i==3) && scale<=50)))check(d.label==0,"severe washout safely rejected");
  else check(d.label==(1<<i),"paper hue across shadows and moderate glare");
 }
 for(int v=0;v<32;v++)for(int delta=-1;delta<=1;delta++){
  int g=v+delta;if(g<0||g>31)continue;
  d.rgb=(v<<11)|(g<<6)|v;d.eval();check(d.label==0,"neutral quantization noise");
 }
 // A previously rejected low-saturation green can be calibrated on its own.
 int pale=(16<<11)|(19<<6)|16;
 sample(1,pale);check(d.learned==2,"one slot effective immediately");
 d.rgb=pale;d.eval();check(d.label==2,"calibrated weak green");
 d.rgb=(12<<11)|(17<<6)|12;d.eval();check(d.label==2,"calibration exposure and white offset invariance");
 d.rgb=printed[0];d.eval();check(d.label==1,"unlearned blue fallback preserved");
 d.reset=1;tick();d.reset=0;
 sample(0,printed[3]);check(d.learned==0,"wrong slot cannot remap red into direction");
 for(int i=0;i<4;i++)sample(i,printed[i]);
 check(d.learned==15,"all four natural colour checks saved");
 for(int i=0;i<4;i++){d.rgb=printed[i];d.eval();check(d.label==(1<<i),"automatic hue remains after teaching");}
 d.rgb=0xffff;d.eval();check(!d.label,"white remains tape");
 std::cout<<"PASS exhaustive 32768 HSV oracle; printed RGB, shadows, glare, neutral rejection and safe teaching\n";
 }catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}}
