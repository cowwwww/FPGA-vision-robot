#include "Vcard_maze.h"
#include <iostream>
#include <stdexcept>
Vcard_maze d;
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}
void n(int k){while(k--)tick();}
void check(bool b,const char*s){if(!b)throw std::runtime_error(s);}
void start_turn(){
 d.reset=1;d.enable=1;d.stopped=0;d.fault=0;d.frame_event=1;d.good=1;d.red=0;
 d.near_bar=0;d.centered=1;d.turn_line=1;d.turn_position=160;d.turn_error=0;
 d.branches=0;d.card=1;d.follow_left=120;d.follow_right=120;tick();d.reset=0;n(8);
 d.branches=5;d.near_bar=1;n(6);d.near_bar=0;n(6);
 check(d.state==3,"setup reached commanded LEFT pivot");
 d.centered=0;d.turn_line=0;n(3);
 d.turn_line=1;d.turn_position=60;d.turn_error=-100;tick();
 check(d.inhibit,"first coherent entering-side line brakes before centre");
 d.frame_event=0;n(24);check(d.state==3&&d.inhibit,"settle alone cannot hand over without fresh frames");
}
int main(){try{
 start_turn();d.centered=1;d.turn_position=160;d.turn_error=0;d.frame_event=1;tick();
 d.frame_event=0;n(5);check(d.state==3&&d.inhibit,"first centered frame must hold, not fall through to trim");
 d.frame_event=1;tick();d.frame_event=0;n(2);check(d.inhibit,"second centered frame remains brake until publication");
 d.frame_event=1;tick();check(d.state==1,"fresh stable centered frames resume following");
 start_turn();d.turn_position=235;d.turn_error=75;d.frame_event=1;tick();d.frame_event=0;n(2);
 check(!d.inhibit&&int16_t(d.left)>0&&int16_t(d.right)<0,"overshot LEFT uses opposite RIGHT trim");
 n(10);check(d.inhibit&&d.state==3,"trim bounded independently of fresh frame cadence");
 d.red=1;d.frame_event=1;d.clk=0;d.eval();check(d.inhibit,"canonical green STOP wins during capture");
 n(5);check(d.state==5&&d.inhibit,"stop remains latched");
 start_turn();d.frame_event=1;d.fault=1;tick();check(d.state==6&&d.inhibit,"hard fault wins during braking hold");
 start_turn();d.turn_line=0;d.centered=0;d.frame_event=1;n(100);
 check(d.state==3&&d.inhibit&&d.left==0&&d.right==0,"lost captured line never resumes original continuous pivot");
 n(1200);
 check(d.state==6&&d.inhibit,"lost exit preserves total bounded turn deadline");
 std::cout<<"PASS V31 early brake, no stale-frame release, centered wait, opposite trim, pulse deadline, STOP/fault and total timeout\n";
}catch(const std::exception&e){std::cerr<<e.what()<<" state="<<int(d.state)<<"\n";return 1;}}
