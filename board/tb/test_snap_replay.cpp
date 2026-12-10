// RTL replay of a frame grab (R7): GRAB_DIR/frame.hex (the grey frame the board's
// line detector saw) is streamed into robot_core with the board's settings for
// that frame (threshold input, dark/bright, robust or bypass) and the adaptive
// state the board judged it with (used thresholds and ready bits, preloaded into
// the detector before the frame starts). The simulated snap_results words must
// equal the board's words in GRAB_DIR/results.json (frame_id excepted: it counts
// frames since reset).
// Usage: snap_replay GRAB_DIR
#include "Vrobot_core.h"
#include "Vrobot_core___024root.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

static Vrobot_core d;
static void tick(){d.clk=0;d.cam_clk=0;d.eval();d.clk=1;d.cam_clk=1;d.eval();}
static void ticks(int n){while(n-->0)tick();}

static std::vector<uint32_t> board_words(const std::string&path){
 std::ifstream f(path);if(!f)throw std::runtime_error("cannot read "+path);
 std::stringstream ss;ss<<f.rdbuf();std::string s=ss.str();
 size_t k=s.find("\"results\"");if(k==std::string::npos)throw std::runtime_error("no results in "+path);
 k=s.find('[',k);size_t e=s.find(']',k);
 std::vector<uint32_t> w;std::stringstream list(s.substr(k+1,e-k-1));std::string item;
 while(std::getline(list,item,','))w.push_back(uint32_t(std::stoul(item)));
 if(w.size()!=8)throw std::runtime_error("expected 8 result words");
 return w;
}

int main(int argc,char**argv){
 Verilated::commandArgs(argc,argv);
 if(argc<2){std::cerr<<"usage: snap_replay GRAB_DIR\n";return 2;}
 std::string dir=argv[1];
 try{
  std::vector<int> px;{std::ifstream f(dir+"/frame.hex");std::string t;while(f>>t)px.push_back(std::stoi(t,nullptr,16));}
  if(px.size()!=320*240)throw std::runtime_error("frame.hex is not a 320 x 240 grey grab");
  std::vector<uint32_t> b=board_words(dir+"/results.json");
  int thr=(b[0]>>8)&0xFF,robust=(b[0]>>2)&1,dark=(b[0]>>1)&1,used_ready=(b[1]>>9)&7;
  d.arst=1;d.pixel_valid=0;d.sof=0;d.eof=0;d.frame_abort=0;d.stop_event=0;d.release_event=0;
  d.sensor_required=0;d.distance_sample=0;d.distance_valid=0;d.distance_mm=0;
  d.threshold=thr;d.dark_line=dark;d.bypass=!robust;
  ticks(8);d.arst=0;ticks(16);
  auto*root=d.rootp;                                         // the board's adaptive state for this frame
  for(int r=0;r<3;r++)root->robot_core__DOT__detector__DOT__auto_threshold[r]=(b[2+r]>>6)&0xFF;
  root->robot_core__DOT__detector__DOT__auto_ready=used_ready;
  for(int y=0;y<240;y++){
   for(int x=0;x<320;x++){
    d.pixel_valid=1;d.x=x;d.y=y;d.gray=px[y*320+x];d.sof=(x==0&&y==0);d.eof=(x==319&&y==239);tick();
   }
   d.pixel_valid=0;d.sof=0;d.eof=0;ticks(4);
  }
  ticks(200);
  std::vector<uint32_t> s(8);
  for(int i=0;i<8;i++)s[i]=d.snap_results[7-i];             // word 0 is the top 32 bits
  bool same=true;
  for(int i=0;i<8;i++){
   uint32_t mask=i==0?0x0000FFFFu:0xFFFFFFFFu;               // frame_id counts frames since reset
   if((s[i]&mask)!=(b[i]&mask)){same=false;std::printf("    word %d: board 0x%08x, RTL replay 0x%08x\n",i,b[i],s[i]);}
  }
  std::printf("%s RTL replay %s: %s/%s threshold %d, row_valid board %u RTL %u\n",same?"PASS":"FAIL",dir.c_str(),
   robust?"robust":"bypass",dark?"dark":"bright",thr,b[1]&7,s[1]&7);
  return same?0:1;
 }catch(const std::exception&e){std::cerr<<"FAIL RTL replay "<<dir<<": "<<e.what()<<"\n";return 1;}
}
