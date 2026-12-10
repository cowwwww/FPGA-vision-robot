#include "Vmotion_measurement.h"
#include "verilated.h"
#include <stdexcept>
#include <iostream>
Vmotion_measurement d;
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}
void ck(bool v,const char*s){if(!v)throw std::runtime_error(s);}
void result(int x,int y,int id){d.dx=x;d.dy=y;d.reference_id=id;d.current_id=id+1;d.result_valid=1;tick();d.result_valid=0;tick();}
int main(){try{d.reset=1;d.enable=0;d.clear=0;d.match_valid=1;tick();d.reset=0;
 result(2,3,0);ck(d.total_x==0&&d.total_y==0,"off must not count");
 d.enable=1;d.eval();ck(d.capture_reset,"new run resets matcher reference");tick();
 result(2,3,1);result(-1,-2,2);ck(int32_t(d.total_x)==1&&int32_t(d.total_y)==1,"signed accumulation");
 d.enable=0;result(3,3,3);ck(d.total_x==1&&d.total_y==1,"freeze when down including inflight result");
 d.enable=1;tick();ck(d.total_x==0&&d.total_y==0,"new run starts zero");
 d.at_search_boundary=1;result(4,0,4);ck(d.total_x==0,"boundary match rejected");
 d.at_search_boundary=0;d.match_valid=0;result(1,1,5);ck(d.total_x==0,"weak match rejected");
 d.match_valid=1;result(-2,3,6);ck(int32_t(d.total_x)==-2&&d.total_y==3,"accepted displacement");
 d.enable=0;d.clear=1;tick();ck(d.total_x==0&&d.total_y==0&&d.capture_reset,"clear works while frozen");
 std::cout<<"PASS V16 measurement enable/freeze/restart/signed/reject/clear\n";
 }catch(std::exception&e){std::cerr<<e.what()<<"\n";return 1;}}
