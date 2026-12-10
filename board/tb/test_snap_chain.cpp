// Frame-grab chain bench: synthetic 640x480 RGB565 camera frames through the
// board's capture, detector and frame_snap_qvga. After warm-up frames it makes
// the PC's request (flips the probes' simulated source), waits for `ready`, and
// writes the snapshot memory to OUT/dump.bin exactly as tcl/grab_jtag.tcl does
// (16-bit words, high byte first). tools/grab.py then decodes it and
// tools/framegrab_golden.py checks the result words against the golden model.
// Usage: snap_chain SCENARIO OUT_DIR   (SCENARIO: auto, bypass, manual, dark, flat)
#include "Vsnap_chain_top.h"
#include "Vsnap_chain_top___024root.h"
#include "verilated.h"
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <iostream>

static Vsnap_chain_top d;
static void tick(){d.pclk=0;d.eval();d.pclk=1;d.eval();}
static void ticks(int n){while(n-->0)tick();}

struct Scene{int bg,line,width,curve,noise,specks;bool dark;};
static uint32_t lcg=12345;
static int noise(int amp){if(!amp)return 0;lcg=lcg*1664525u+1013904223u;return int((lcg>>16)%(2*amp+1))-amp;}

// QVGA scene value at column u (0..319), row v (0..239) for frame f.
static int scene(const Scene&s,int u,int v,int f){
 int centre=160+(s.curve*(120-v))/120+(f%2);          // a gentle curve, one pixel of jitter per frame
 int g=s.bg+noise(s.noise);
 if(u>=centre-s.width/2 && u<centre+s.width/2)g=s.line+noise(s.noise);
 if(s.specks && (u==40||u==41||u==270) && v%20==0)g=255; // isolated glare
 if(g<0)g=0;if(g>255)g=255;
 return g;
}
static uint16_t rgb565(int g){return uint16_t(((g>>3)<<11)|((g>>2)<<5)|(g>>3));}

static void frame(const Scene&s,int f){
 d.vsync=1;d.href=0;ticks(2000);
 d.vsync=0;ticks(1000);
 for(int y=0;y<480;y++){
  for(int x=0;x<640;x++){
   uint16_t p=rgb565(scene(s,x>>1,y>>1,f));
   d.href=1;d.data=p>>8;tick();d.data=p&0xFF;tick();
  }
  d.href=0;d.data=0;ticks(160);
 }
 ticks(1000);
}

int main(int argc,char**argv){
 Verilated::commandArgs(argc,argv);
 if(argc<3){std::cerr<<"usage: snap_chain SCENARIO OUT_DIR\n";return 2;}
 std::string name=argv[1],out=argv[2];
 Scene s{170,250,20,30,4,1,false};
 d.bypass=0;d.dark_line=0;d.threshold=0;
 if(name=="auto"){}
 else if(name=="bypass"){d.bypass=1;}
 else if(name=="manual"){d.threshold=208;}
 else if(name=="dark"){s={210,40,20,-30,4,0,true};d.dark_line=1;d.threshold=96;}
 else if(name=="flat"){s={200,206,20,0,3,0,false};}   // low contrast: automatic mode must reject it
 else {std::cerr<<"unknown scenario "<<name<<"\n";return 2;}
 try{
  d.rst=1;d.href=0;d.vsync=0;d.data=0;ticks(20);d.rst=0;ticks(20);
  auto*root=d.rootp;
  int f=0;
  for(;f<3;f++)frame(s,f);                                   // warm-up: adaptive thresholds settle
  root->snap_chain_top__DOT__snap__DOT__probes_u__DOT__src_jtag^=1;  // the PC's request
  for(;f<8 && !d.snap_ready;f++)frame(s,f);
  ticks(50000);
  if(!d.snap_ready)throw std::runtime_error("snapshot not ready after 8 frames");
  const int depth=7+2*8+160*240+1;
  std::string path=out+"/dump.bin";
  FILE*fp=std::fopen(path.c_str(),"wb");
  if(!fp)throw std::runtime_error("cannot write "+path);
  for(int i=0;i<depth;i++){
   uint16_t w=root->snap_chain_top__DOT__snap__DOT__ram_u__DOT__mem[i];
   std::fputc(w>>8,fp);std::fputc(w&0xFF,fp);
  }
  std::fclose(fp);
  std::cout<<"PASS snap chain "<<name<<": request after 3 frames, snapshot ready after "<<f
           <<" frames, "<<depth<<" words written to "<<path<<"\n";
 }catch(const std::exception&e){std::cerr<<"FAIL snap chain "<<name<<": "<<e.what()<<"\n";return 1;}
 return 0;
}
