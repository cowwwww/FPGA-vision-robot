#include "Vcommand_distance.h"
#include "verilated.h"
#include <iostream>
#include <stdexcept>
Vcommand_distance d;
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}
void ms(int n){while(n--){tick();tick();}}
void check(bool b,const char*m){if(!b)throw std::runtime_error(m);}
void clear(){d.clear=1;tick();d.clear=0;}
int main(int argc,char**argv){Verilated::commandArgs(argc,argv);try{
 d.reset=1;d.clear=0;d.left_mmps=0;d.right_mmps=0;tick();d.reset=0;ms(1000);check(d.centimetres_bcd==0,"stopped distance");
 d.left_mmps=120;d.right_mmps=120;ms(1000);check(d.centimetres_bcd==0x12,"120 mm/s for one second is 12 cm");
 d.left_mmps=0;d.right_mmps=0;ms(1000);check(d.centimetres_bcd==0x12,"zero command freezes distance");
 clear();d.left_mmps=uint16_t(-120);d.right_mmps=uint16_t(-120);ms(1000);check(d.centimetres_bcd==0x12,"reverse adds path length");
 clear();d.left_mmps=120;d.right_mmps=uint16_t(-120);ms(1000);check(d.centimetres_bcd==0,"in-place rotation has no centre translation");
 clear();d.left_mmps=120;d.right_mmps=0;ms(1000);check(d.centimetres_bcd==6,"centre speed averages wheels");
 clear();d.left_mmps=500;d.right_mmps=500;ms(200000);check(d.centimetres_bcd==0x10000,"decimal carries across four places");
 clear();ms(20000000);check(d.centimetres_bcd==0x999999&&d.saturated,"saturates instead of wrapping");
 clear();check(d.centimetres_bcd==0&&!d.saturated,"clear releases saturation");
 std::cout<<"PASS command distance: zero, forward, reverse, differential drive, in-place turn, decimal carries, saturation and clear\n";
 }catch(const std::exception&e){std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}}
