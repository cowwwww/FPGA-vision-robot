#include "Vsonar_chain_top.h"
#include "verilated.h"
#include <iostream>
#include <stdexcept>
Vsonar_chain_top d;
int samples=0,last_mm=0;
void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
void tick(){d.clk=0;d.eval();if(d.sample){samples++;last_mm=d.distance;}d.clk=1;d.eval();}
void ticks(int n){while(n--)tick();}
void reset(){d.reset=1;d.echo=0;d.start_measure=0;ticks(8);d.reset=0;ticks(8);samples=0;}
void measure(int width){
 int before=samples;d.start_measure=1;ticks(16);d.start_measure=0;
 int high=0;while(d.trig){high++;tick();}
 check(high>=425,"trigger must last about 440 cycles including startup");
 ticks(20000);d.echo=1;ticks(width);d.echo=0;ticks(20);
 check(samples==before+1,"one result per echo");
 ticks(4390400);
}
int main(int argc,char**argv){Verilated::commandArgs(argc,argv);try{
 reset();check(d.fault&&!d.fresh&&d.status==0,"startup has no reading");
 measure(350*256);check(last_mm>=349&&last_mm<=351,"350 mm scale");
 check(d.fresh&&!d.fault&&d.distance_bcd==0x0350,"fresh decimal distance");
 measure(350*256);measure(350*256);check(!d.blocked,"three clear samples release obstacle stop");
 measure(100*256);check(d.blocked&&!d.fault,"near obstacle is not a sensor fault");
 measure(1668352);check(last_mm==4000&&d.fresh,"38 ms no-return echo means out of range");
 measure(500*256);measure(500*256);check(!d.blocked,"recover after out-of-range echo");
 ticks(13171201);check(d.fault&&!d.fresh&&d.status==3&&d.distance_bcd==0,"unplugged sensor clears stale display");
 measure(500*256);check(d.fresh&&!d.fault&&d.blocked,"first return is fresh but waits for clear samples");
 measure(500*256);measure(500*256);check(!d.blocked,"reconnected sensor recovers");
 measure(10);check(d.fault&&d.status==2&&!d.fresh,"zero-distance glitch rejected");
 reset();d.echo=1;ticks(8);d.start_measure=1;ticks(1000);
 check(!d.trig&&samples==0&&d.fault,"stuck high cannot become a valid reading at startup");
 std::cout<<"PASS sonar: teacher trigger, mm scale, obstacle, no object, stale display, recovery, invalid pulse, stuck echo\n";
 }catch(const std::exception&e){std::cerr<<"FAIL sonar: "<<e.what()<<'\n';return 1;}}
