#include "Vv25_colour_chain_top.h"
#include <stdexcept>
#include <iostream>
#include <fstream>
#include <vector>
Vv25_colour_chain_top d;
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}
void ck(bool b,const char*s){if(!b)throw std::runtime_error(s);}
int paper[6][3]={{21,61,224},{25,153,58},{242,216,32},{224,32,32},{255,255,255},{128,128,128}};
void frame(int colour,int brightness,int wash,bool holes,bool clipped=false,int strip_length=0){
 int c[3];for(int i=0;i<3;i++)c[i]=(paper[colour][i]*brightness/100)*(100-wash)/100+255*wash/100;
 int rgb=((c[0]>>3)<<11)|((c[1]>>2)<<5)|(c[2]>>3);
 bool event=false;
 for(int y=0;y<240;y++)for(int x=0;x<320;x++){
  d.valid_in=1;d.sof_in=x==0&&y==0;d.eof_in=x==319&&y==239;d.x_in=x;d.y_in=y;
  bool card=strip_length ? (x>=156&&x<164&&y>=80&&y<80+strip_length):clipped ? (x<230&&y>=60):(x>=120&&x<200&&y>=70&&y<150);
  // White tape on dark ground; glossy bands cover half the card area.
  d.rgb_in=x>=156&&x<164?0xffff:0x1082;
  if(card)d.rgb_in=holes&&(x%16<8)?0xffff:rgb;
  d.gray_in=((d.rgb_in>>11)*77+((d.rgb_in>>6)&31)*150+(d.rgb_in&31)*29)>>5;
  tick();event|=d.result_valid;
 }
 d.valid_in=0;d.sof_in=0;d.eof_in=0;
 for(int i=0;i<3;i++){tick();event|=d.result_valid;}
 ck(event&&d.good,"complete frame result");
 int expected=colour<3?1<<colour:0;
 if(d.card!=expected||bool(d.red_target)!=(colour==3)){
  std::cerr<<"colour="<<colour<<" brightness="<<brightness<<" wash="<<wash<<" holes="<<holes<<" card="<<int(d.card)<<" red="<<int(d.red_target)<<"\n";
  throw std::runtime_error("RGB565 full colour chain classification");
 }
}
void real_green(){
 std::ifstream f("board/tb/real_green_v26.hex");
 std::vector<unsigned> pixels;unsigned v;
 while(f>>std::hex>>v)pixels.push_back(v);
 ck(pixels.size()==160*120,"real camera fixture size");
 for(int y=0;y<240;y++)for(int x=0;x<320;x++){
  d.valid_in=1;d.sof_in=x==0&&y==0;d.eof_in=x==319&&y==239;d.x_in=x;d.y_in=y;
  d.rgb_in=pixels[(y/2)*160+x/2];
  d.gray_in=((d.rgb_in>>11)*77+((d.rgb_in>>6)&31)*150+(d.rgb_in&31)*29)>>5;tick();
 }
 d.valid_in=0;d.sof_in=0;d.eof_in=0;for(int i=0;i<3;i++)tick();
 ck(d.card==2,"real cyan-shifted green paper detected");
 ck(!d.red_target,"real wooden desk must not trigger red stop");
}
int main(){try{
 d.reset=1;tick();tick();d.reset=0;
 for(int colour=0;colour<6;colour++)for(int brightness:{35,50,75,100})
  for(int wash:{0,20})for(bool holes:{false,true})frame(colour,brightness,wash,holes);
 for(int colour=0;colour<6;colour++)frame(colour,70,20,true,true);
 ck(!d.red_target,"neutral image cannot stop as red");
 for(int colour=0;colour<4;colour++)for(int len:{20,40,60})frame(colour,70,0,false,false,len);
 real_green();
 std::cout<<"PASS V26 real green camera replay + V25 RGB565 marker_stream -> direction_card/mission_vision: 114 frames (including clipped A4 cards), four printed hues, shadow, washout, local glare, white/grey\n";
 }catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}}
