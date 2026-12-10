#include "Vdirection_card.h"
#include <stdexcept>
#include <iostream>
Vdirection_card d;
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}
void ck(bool v,const char*s){if(!v)throw std::runtime_error(s);}
void frame(int mode,int col=0x001f){
 for(int y=0;y<240;y++)for(int x=0;x<320;x++){
  d.pixel_valid=1;d.sof=x==0&&y==0;d.eof=x==319&&y==239;d.x=x;d.y=y;
  bool rect=x>=148&&x<172&&y>=80&&y<120;
  d.rgb565=0xffff;
  if(mode==0&&rect)d.rgb565=col;
  if(mode==1&&rect&&((x+y)%3==0))d.rgb565=col; // 2/3 highlight holes
  if(mode==2&&x%8==0&&y%8==0)d.rgb565=col; // scattered clutter
  if(mode==3){if(rect)d.rgb565=col;if(x>=180&&x<196&&y>=80&&y<100)d.rgb565=0x07e0;}
  if(mode==4&&y==100)d.rgb565=col; // thin streak
  if(mode==5)d.rgb565=col; // full background
  if(mode==6&&x>=150&&x<158&&y>=80&&y<88)d.rgb565=col; // below area floor
  if(mode==7&&x>=20&&x<300&&y>=40&&y<200)d.rgb565=col;
  if(mode>=8 && mode<=10 && x>=156 && x<164 && y>=80 && y<80+(mode-7)*20)d.rgb565=col;
  tick();
 }
 d.pixel_valid=0;d.sof=0;d.eof=0;tick();
}
int main(){try{
 d.reset=1;tick();d.reset=0;
 for(int c=0;c<3;c++){frame(0,c==0?0x001f:c==1?0x07e0:0xffe0);ck(d.card==(1<<c),"small rectangular card");}
 for(int c=0;c<3;c++)for(int m=8;m<=10;m++){frame(m,c==0?0x001f:c==1?0x07e0:0xffe0);ck(d.card==(1<<c),"tape-width 8px strip 20/40/60px long");}
 frame(7);ck(d.card==1,"nearby large rectangle accepted");
 frame(1);ck(d.card==1,"highlight holes tolerated");
 frame(2);ck(d.card==0,"scattered colour rejected");
 frame(3);ck(d.card==3,"two cards remain ambiguous");
 frame(4);ck(d.card==0,"thin streak rejected");
 frame(5);ck(d.card==0,"full coloured background rejected");
 frame(6);ck(d.card==0,"tiny noise rejected");
 frame(0);d.frame_abort=1;tick();ck(d.card==0,"abort clears stale card");
 std::cout<<"PASS V25 rectangle, glare holes, clutter, ambiguity, abort\n";
 }catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}}
