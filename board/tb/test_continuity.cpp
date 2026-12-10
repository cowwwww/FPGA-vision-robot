#include "Vnavigation_fsm.h"
#include "verilated.h"
#include <iostream>
#include <stdexcept>
Vnavigation_fsm d;
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}
void ticks(int n){while(n--)tick();}
void check(bool b,const char*m){if(!b)throw std::runtime_error(m);}
// V5: dropout hold belongs to the group's stages, so it runs with bypass=0 (SW0 off).
void reset(){d.reset=1;d.stopped=0;d.stop_event=0;d.feature_valid=0;d.bypass=0;d.sensor_required=1;d.sensor_fault=0;d.obstacle=0;d.heading=0;d.basic_error=5;d.advanced_error=7;tick();d.reset=0;tick();}
void frame(bool good=true,int valid=7){d.feature_valid=1;d.frame_good=good;d.row_valid=valid;tick();d.feature_valid=0;tick();}
void acquire(){frame();check(d.inhibit,"need three fresh frames 1");frame();check(d.inhibit,"need three fresh frames 2");frame();check(!d.inhibit,"third usable frame enables motion");}
int main(int argc,char**argv){Verilated::commandArgs(argc,argv);try{
 reset();acquire();d.advanced_error=100;frame(true,0);
 check(!d.inhibit&&d.state==7&&d.steering==7&&d.speed==154,"first miss holds last valid command");
 frame(true,0);check(!d.inhibit&&d.state==7,"second miss tolerated");
 d.advanced_error=8;frame();check(!d.inhibit&&d.state==2&&d.steering==8,"single good frame resumes from hold");
 frame(true,0);frame(true,0);frame(true,0);check(d.inhibit&&d.state==3,"third miss must stop");
 acquire();frame(false,0);check(d.inhibit,"malformed input cannot be held");
 acquire();ticks(75);frame(true,0);ticks(30);check(d.inhibit,"hold wall-clock budget expires without further frames");
 acquire();ticks(205);check(d.inhibit,"stale camera stops");acquire();
 frame(true,0);d.obstacle=1;d.eval();check(d.inhibit&&d.state==5,"obstacle immediately overrides hold");tick();d.obstacle=0;acquire();
 frame(true,0);d.sensor_fault=1;d.eval();check(d.inhibit&&d.state==4,"sensor fault immediately overrides hold");tick();d.sensor_fault=0;acquire();
 frame(true,0);d.stop_event=1;d.eval();check(d.inhibit&&d.state==6,"emergency stop immediately overrides hold");tick();d.stop_event=0;acquire();
 reset();frame(true,0);check(d.inhibit,"cannot start without valid line history");
 reset();d.bypass=1;acquire();check(d.state==1&&d.steering==5,"bypass drives on the basic near-row error");
 frame(true,0);check(d.inhibit&&d.state==3,"bypass (SW0) has no dropout hold");
 std::cout<<"PASS continuity: two-frame dropout hold, 100-cycle bound, last steering, reacquisition, startup, camera timeout, immediate safety overrides and no hold in bypass\n";
 }catch(const std::exception&e){std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}}
