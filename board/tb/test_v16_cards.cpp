#include "Vcard_maze.h"
#include "verilated.h"
#include <stdexcept>
#include <iostream>
Vcard_maze d;
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}
void n(int k){while(k--)tick();}
void ck(bool v,const char*s){if(!v)throw std::runtime_error(s);}
void reset(){d.reset=1;d.enable=1;d.stopped=0;d.fault=0;d.frame_event=1;d.good=1;d.red=0;d.near_bar=0;d.centered=1;d.branches=0;d.card=0;d.follow_left=120;d.follow_right=120;tick();d.reset=0;n(8);}
void junction(int mask,bool usable_card=true){d.branches=mask;d.near_bar=1;n(8);ck(d.state==(usable_card?2:7),"junction approaches only with a usable card");d.near_bar=0;n(740);}
int main(){try{
 reset();d.card=1;n(5);ck(d.state==1,"roadside card does not initiate turn");d.card=0;n(10);junction(5);ck(d.state==3&&d.choice==1&&int16_t(d.left)<0&&int16_t(d.right)>0,"remember left sign and pivot at junction");
 n(500);ck(d.state==3,"must leave incoming line before exit lock");d.centered=0;n(5);d.centered=1;n(5);ck(d.state==1,"reacquire after turn");
 d.branches=0;n(8);junction(5,false);ck(d.state==7&&d.inhibit,"consumed sign cannot command next junction");
 d.card=2;n(6);ck(d.state==7,"unavailable straight direction keeps stop");d.card=0;n(3);d.near_bar=1;d.card=4;n(6);
 ck(d.state==2&&d.choice==4&&d.left>0&&d.right>0,"new available sign accepted without removal, then approach");
 d.near_bar=0;n(420);ck(d.state==2,"late card must still complete axle advance");n(145);ck(d.state==3&&d.choice==4,"new available sign pivots only after advance");
 // Left/forward and right/forward shapes are normal bends on this course.
 for(int mask:{1,2,3,4,6}){reset();d.card=1;n(6);d.branches=mask;d.near_bar=1;n(40);ck(d.state==1&&d.visits==0,"one-sided bend must not wait for a card");}
 for(int mask:{5,7})for(int sign:{1,2,3,4,5,6,7}){
  reset();d.card=sign;n(6);bool usable=sign==1||sign==4;
  ck(d.choice==(usable?sign:0),"only blue and yellow are direction commands");
  d.card=0;d.branches=mask;d.near_bar=1;n(8);d.near_bar=0;n(420);
  ck(d.state==(usable?2:7),"only a valid single left/right card advances");
  n(145);ck(d.state==(usable?3:7),"no green or mixed colour may execute straight or turn");
 }
 reset();d.card=3;n(8);d.card=0;junction(7,false);ck(d.state==7,"mixed colours are not a direction");
 reset();d.card=1;n(6);d.card=0;n(2510);junction(5,false);ck(d.state==7 && d.choice==0,"expired sign cannot command a later junction");
 reset();d.red=1;n(5);ck(d.state==5&&d.inhibit&&d.left==0&&d.right==0,"red goal stops and latches");d.red=0;n(10);ck(d.state==5,"goal persists");
 reset();d.fault=1;tick();ck(d.state==6&&d.inhibit,"fault wins");
 std::cout<<"PASS V30 left/right-only forks, retired green, mixed/consumed/expired cards, signed turns, red goal\n";
 }catch(std::exception&e){std::cerr<<e.what()<<" state="<<int(d.state)<<"\n";return 1;}}
