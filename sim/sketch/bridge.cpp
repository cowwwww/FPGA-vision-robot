#include "Vfast_top.h"
#include "verilated.h"
#include <cstdint>
double sc_time_stamp(){return 0;}
struct Robot {
 Vfast_top d; uint64_t cycles=0; int frames=0;
 void tick(){d.range_sample=(cycles++%200000)==0;d.clk=0;d.eval();d.clk=1;d.eval();}
 Robot(){d.reset=1;d.pixel_valid=0;d.sof=0;d.eof=0;d.release_event=0;d.range_mm=4000;for(int i=0;i<20;i++)tick();d.reset=0;}
};
extern "C" {
void* create_robot(){return new Robot;}
void delete_robot(void* p){delete static_cast<Robot*>(p);}
void step_robot(void* p,const uint16_t* pixels,int distance,int* out){
 auto& r=*static_cast<Robot*>(p);auto& d=r.d;
 d.range_mm=distance<0?4000:distance>4000?4000:distance;
 d.release_event=(++r.frames==4);r.tick();d.release_event=0;
 for(int y=0;y<240;y++)for(int x=0;x<320;x++){
  auto rgb=pixels[y*320+x];int red=rgb>>11,green=(rgb>>5)&63,blue=rgb&31;
  d.gray=((red<<3|red>>2)+2*(green<<2|green>>4)+(blue<<3|blue>>2))/4;
  d.rgb565=rgb;d.x=x;d.y=y;d.pixel_valid=1;d.sof=x==0&&y==0;d.eof=x==319&&y==239;r.tick();
 }
 d.pixel_valid=0;d.sof=0;d.eof=0;for(int i=0;i<3167;i++)r.tick();
 // 19 fields. Wheels are actual signed PWM from a completed RTL UART packet.
 out[0]=int16_t(d.left);out[1]=int16_t(d.right);out[2]=d.state;out[3]=d.depth;out[4]=d.visits;
 out[5]=d.stopped;out[6]=d.rows;out[7]=d.branches;out[8]=d.centres;out[9]=d.nav_state;
 out[10]=d.card;out[11]=d.pending;out[12]=d.options;out[13]=d.near_bar;out[14]=d.good;
 out[15]=d.inhibit;out[16]=d.fault;out[17]=d.red_seen;out[18]=d.corner_debug;
}
}
