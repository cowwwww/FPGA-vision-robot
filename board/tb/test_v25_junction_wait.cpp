#include "Vcard_maze.h"
#include "verilated.h"
#include <iostream>
#include <stdexcept>
Vcard_maze d;
void ck(bool v,const char*s){if(!v)throw std::runtime_error(s);}
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}
void n(int k){while(k--)tick();}
void reset(){d.reset=1;d.enable=1;d.stopped=0;d.fault=0;d.frame_event=1;d.good=1;d.red=0;d.near_bar=0;d.centered=1;d.branches=0;d.card=0;d.follow_left=120;d.follow_right=120;tick();d.reset=0;n(8);}
void park(){d.branches=5;d.near_bar=1;tick();d.clk=0;d.eval();ck(d.inhibit&&d.left==0&&d.right==0,"confirming junction frame must brake");tick();ck(d.state==7,"park before axle approach");}
void advance(){ck(d.state==2&&d.left>0&&d.right>0,"new card must advance before pivot");d.near_bar=0;n(539);ck(d.state==2,"must complete axle travel");n(4);}
int main(){try{
#ifdef LEGACY
 reset();d.branches=5;d.near_bar=1;n(8);ck(d.state==2,"legacy approaches without preplaced card");
 d.near_bar=0;n(735);ck(d.state==7&&d.inhibit,"legacy stops after axle advance");
 d.card=1;n(6);ck(d.state==8&&d.inhibit,"legacy waits for card removal");
 d.card=0;n(5);ck(d.state==3&&d.choice==1,"legacy removal permits turn");
 std::cout<<"PASS V25 legacy PREPLACED=0 approach/show/remove flow\n";
#else
 for(int one:{1,2,3,4,6}){reset();d.branches=one;d.near_bar=1;n(40);ck(d.state==1&&!d.inhibit&&d.visits==0,"single exit must remain ordinary following");}
 reset();d.branches=5;n(1);d.branches=1;n(40);ck(d.state==1,"one-frame false fork must not park");
 // Both arms are required; an earlier blue must not beat a new yellow.
 reset();d.card=1;n(6);d.card=0;n(20);d.card=4;d.branches=5;d.near_bar=1;n(2);
 ck(d.state==7&&d.inhibit,"new yellow vetoes previously remembered blue before approach");
 n(7);advance();ck(d.state==3&&d.choice==4&&int16_t(d.left)>0&&int16_t(d.right)<0,"confirmed replacement yellow pivots right");
 // Shallow turns can reacquire before the former 400 ms mandatory pivot.
 d.centered=0;n(110);d.centered=1;tick();d.clk=0;d.eval();ck(d.inhibit,"brake on first fresh outgoing frame");
 d.frame_event=0;n(20);ck(d.state==3,"one fresh frame cannot finish turn");
 d.frame_event=1;tick();d.frame_event=0;n(3);ck(d.state==1,"two outgoing frames finish a shallow turn before 400 ms");d.frame_event=1;
 reset();park();d.card=1;n(6);advance();d.centered=1;n(600);ck(d.state==3,"old centred stem cannot finish turn until it has been left");
 d.centered=0;n(2000);ck(d.state==6&&d.inhibit,"lost exit has bounded pivot time");
 reset();park();n(25000);ck(d.state==7&&d.inhibit&&d.visits==1,"wait indefinitely without repeating visit");
 d.card=2;n(10);ck(d.state==7&&d.inhibit,"unavailable straight remains stopped");
 d.card=4;n(6);advance();ck(d.state==3&&d.choice==4,"replacement available card turns right after advance");
 n(405);d.centered=0;n(4);d.centered=1;n(5);ck(d.state==1,"turn reacquires outgoing line");
 d.branches=0;d.near_bar=0;n(8);park();n(10);ck(d.state==7,"unchanged consumed card cannot command next junction");
 reset();park();d.branches=0;d.near_bar=0;n(10);d.card=1;n(6);ck(d.state==2,"covered junction preserves options");advance();ck(d.state==3&&d.choice==1,"previously observed near bar survives card occlusion while waiting");
 reset();park();d.red=1;d.clk=0;d.eval();ck(d.inhibit,"red inhibits immediately");n(5);ck(d.state==5&&d.inhibit,"red goal latches during wait");d.red=0;n(10);ck(d.state==5,"red goal persists");
 reset();park();d.good=0;d.clk=0;d.eval();ck(d.inhibit,"bad frame inhibited");tick();ck(d.state==6,"bad frame fails safe");
 reset();park();d.fault=1;tick();ck(d.state==6&&d.inhibit,"fault fails safe");
 reset();park();d.stopped=1;tick();ck(d.state==0&&d.inhibit,"stop resets pending transaction");
 std::cout<<"PASS V30 opposing-card veto, shallow-turn reacquisition, bounded pivot, left/right-only forks; V25 early junction wait, immediate brake, indefinite wait, card replacement, axle approach, consumed card, red/bad-frame/fault/stop\n";
#endif
}catch(std::exception&e){std::cerr<<e.what()<<" state="<<int(d.state)<<"\n";return 1;}}
