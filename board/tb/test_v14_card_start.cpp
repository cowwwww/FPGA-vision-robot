#include "Vcard_maze.h"
#include "verilated.h"
#include <iostream>
#include <stdexcept>
Vcard_maze d;void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}void ck(bool x,const char*s){if(!x)throw std::runtime_error(s);}
int main(int argc,char**argv){Verilated::commandArgs(argc,argv);try{d.reset=1;d.enable=1;d.stopped=0;d.fault=0;d.frame_event=0;d.good=1;d.red=0;d.near_bar=0;d.centered=0;d.branches=0;d.card=0;d.follow_left=0;d.follow_right=0;tick();d.reset=0;d.frame_event=1;for(int i=0;i<5;i++)tick();ck(d.state==0&&d.inhibit,"no valid follower must not start");d.follow_left=180;d.follow_right=-180;tick();ck(d.state==1&&!d.inhibit&&int16_t(d.left)==180&&int16_t(d.right)==-180,"off-center valid follower can align in card mode");d.stopped=1;tick();ck(d.inhibit&&d.left==0&&d.right==0,"stop overrides off-center alignment");d.stopped=0;d.follow_left=0;d.follow_right=0;d.good=0;tick();ck(d.state==6&&d.inhibit,"bad frame fails safely");std::cout<<"PASS card mode off-center start and invalid/stop gates\n";}catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}}
