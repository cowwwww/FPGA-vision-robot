#include "Vcamera_motion.h"
#include "verilated.h"
#include <stdexcept>
#include <iostream>
Vcamera_motion d;
void ck(bool v,const char*s){if(!v)throw std::runtime_error(s);}
int seen=0,dx=0,dy=0,valid=0,boundary=0;
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();if(d.result_valid){seen++;dx=d.dx&32?int(d.dx)-64:int(d.dx);dy=d.dy&32?int(d.dy)-64:int(d.dy);valid=d.match_valid;boundary=d.at_search_boundary;}}
int pattern(int x,int y){unsigned a=(unsigned)(x+1000)*2654435761u^(unsigned)(y+1000)*2246822519u;a^=a>>13;a*=3266489917u;return (a>>16)&255;}
void frame(int sx,int sy){for(int y=0;y<240;y++)for(int x=0;x<320;x++){d.pixel_valid=1;d.sof=x==0&&y==0;d.eof=x==319&&y==239;d.x=x;d.y=y;d.gray=pattern(x-sx,y-sy);tick();}d.pixel_valid=0;d.sof=0;d.eof=0;for(int i=0;i<400000;i++)tick();}
void test(int x,int y,bool edge){d.reset=1;tick();d.reset=0;seen=0;frame(0,0);frame(x,y);ck(seen>0,"matcher result missing");ck(dx==x&&dy==y,"translation mismatch");ck(valid,"textured shift should match");ck(bool(boundary)==edge,"search boundary flag");}
int main(){try{test(3,8,false);test(-3,-8,false);test(0,10,false);test(0,11,true);std::cout<<"PASS V19 expanded search +/-8,+10 and boundary11; valid translation sign\n";}catch(std::exception&e){std::cerr<<e.what()<<" dx="<<dx<<" dy="<<dy<<" valid="<<valid<<"\n";return 1;}}
