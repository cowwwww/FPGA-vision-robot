#define main legacy_regression_main
#include "test_board.cpp"
#undef main
int completed=0;
void packets(int n){int limit=200000;while(n && limit--){tick();if(d.packet_done){n--;completed++;}}require(n==0,"packet timeout");}
std::string pair(int l,int r){return "{\"T\":11,\"L\":"+std::to_string(l)+",\"R\":"+std::to_string(r)+"}\n";}
int main(){try{
 reset();packets(6);require(lines().back()==zero,"rest zero");
 auto start=lines().size();d.inhibit=0;d.left=80;d.right=80;packets(9);auto a=lines();
 for(size_t i=start;i<start+6;i++)require(a[i]==pair(75,75),"six bounded start packets");
 for(size_t i=start+6;i<a.size();i++)require(a[i]==pair(68,68),"burst ends without retrigger");
 packets(20);require(lines().back()==pair(68,68),"constant drive must not repeat kick");
 // A short intentional zero cannot rearm repeated launches.
 d.left=0;d.right=0;packets(3);require(lines().back()==zero,"zero during short rest");
 d.left=80;d.right=80;packets(1);require(lines().back()==pair(68,68),"short zero does not rearm");
 d.left=0;d.right=0;packets(6);d.left=32;d.right=128;packets(1);
 require(lines().back()==pair(75,89),"common lift preserves differential");
 require(int16_t(d.sent_left_mmps)==318 && int16_t(d.sent_right_mmps)==392,"estimate reflects boosted packet");
 d.inhibit=1;packets(2);require(lines().back()==zero,"inhibit cancels burst");
 d.left=0;d.right=0;packets(6);d.inhibit=0;d.left=0;d.right=80;packets(1);
 require(lines().back()==pair(0,75),"zero wheel stays zero during burst");
 d.inhibit=1;tick();d.inhibit=0;packets(1);require(lines().back()==zero,"brief inhibit retained during burst");
 d.left=0;d.right=0;packets(6);d.left=uint16_t(-80);d.right=uint16_t(-80);packets(1);
 require(lines().back()==pair(-75,-75),"reverse signs retained");
 d.inhibit=1;packets(6);d.inhibit=0;d.left=180;d.right=uint16_t(-180);packets(1);
 require(lines().back()==pair(85,-85),"pivot floor independent of kick");
 std::cout<<"PASS V21 finite start, rearm, unchanged delta/zero/sign, stop and transmitted estimate\n";
 }catch(std::exception&e){std::cerr<<"FAIL "<<e.what()<<" latest="<<(lines().empty()?"none":lines().back());return 1;}}
