#include "Vdirection_card.h"
#include "verilated.h"
#include <stdexcept>
#include <iostream>
Vdirection_card d;
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}
void ck(bool v,const char*s){if(!v)throw std::runtime_error(s);}
void frame(int col,int cx,bool mixed=false){for(int y=0;y<240;y++)for(int x=0;x<320;x++){
 d.pixel_valid=1;d.sof=x==0&&y==0;d.eof=x==319&&y==239;d.x=x;d.y=y;
 d.rgb565=(x>=cx&&x<cx+36&&y>=35&&y<71)?col:0;
 if(mixed&&x>=230&&x<266&&y>=35&&y<71)d.rgb565=0x07e0;
 tick();}d.pixel_valid=0;d.sof=0;d.eof=0;tick();}
int main(){try{d.reset=1;tick();d.reset=0;
 frame(0x001f,12);ck(d.card==1,"left roadside blue");
 frame(0x07e0,270);ck(d.card==2,"right roadside green");
 frame(0xffe0,20);ck(d.card==4,"roadside yellow");
 frame(0x001f,12,true);ck(d.card==3,"mixed colours flagged not priority selected");
 frame(0xffff,12);ck(d.card==0,"white line is not a card");
 std::cout<<"PASS V16 full-pixel roadside colours and white rejection\n";
 }catch(std::exception&e){std::cerr<<e.what()<<"\n";return 1;}}
