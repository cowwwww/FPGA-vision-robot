#include "Vimage_distance_display.h"
#include "verilated.h"
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <vector>
Vimage_distance_display d;
void require(bool b,const char*s){if(!b)throw std::runtime_error(s);}
void tick(){uint32_t old=d.millimetres_bcd;int n=d.negative,s=d.saturated;d.clk=0;d.eval();d.clk=1;d.eval();if(!d.reset&&!d.updated)require(old==d.millimetres_bcd&&n==d.negative&&s==d.saturated,"outputs must update atomically");}
void reset(){d.reset=1;tick();d.reset=0;require(d.millimetres_bcd==0&&!d.negative&&!d.saturated,"reset outputs");}
uint32_t decimal(){uint32_t n=0,m=1;for(int i=0;i<6;i++){int digit=(d.millimetres_bcd>>(4*i))&15;require(digit<=9,"invalid BCD digit");n+=digit*m;m*=10;}return n;}
void check(int32_t y){int64_t a=y;a=a<0?-a:a;uint64_t mm=uint64_t(a)*194/100;require(decimal()==(mm>999999?999999:mm),"incorrect scaled millimetres");require(d.negative==(y<0),"wrong captured sign");require(d.saturated==(mm>999999),"wrong saturation flag");}
void wait_update(){int cycles=0;do{tick();require(++cycles<100,"conversion timeout");}while(!d.updated);}
void stable(int32_t y){d.image_total_y=uint32_t(y);wait_update();check(y);}
int main(int argc,char**argv){Verilated::commandArgs(argc,argv);try{
 reset();for(int32_t y:std::vector<int32_t>{0,1,-1,2,-2,3,-3,50,-50,100,12345,-12345,515462,515463,515464,-515463,-515464,INT32_MAX,INT32_MIN})stable(y);
 uint32_t rng=0x4511;for(int i=0;i<2000;i++){rng^=rng<<13;rng^=rng>>17;rng^=rng<<5;stable(int32_t(rng));stable(int32_t(rng%3000000)-1500000);}
 reset();d.image_total_y=12345;tick(); // sampled input
 for(int i=0;i<12;i++)tick();d.image_total_y=uint32_t(-67890);wait_update();check(12345);wait_update();check(-67890);
 d.image_total_y=uint32_t(INT32_MIN);tick();for(int i=0;i<25;i++)tick();reset();stable(50);
 std::cout<<"PASS: 4019 signed/boundary/random conversions, atomic publication, input snapshot, mid-conversion reset\n";
 }catch(const std::exception&e){std::cerr<<"FAIL "<<e.what()<<" bcd="<<std::hex<<d.millimetres_bcd<<"\n";return 1;}}
