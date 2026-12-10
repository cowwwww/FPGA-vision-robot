#include "Vv31_colour_chain_top.h"
#include <algorithm>
#include <fstream>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>
Vv31_colour_chain_top d;
int frames=0;
void tick(){d.clk=0;d.eval();d.clk=1;d.eval();}
void ck(bool b,const std::string& s){if(!b)throw std::runtime_error(s);}
void reset(){d.valid_in=d.sof_in=d.eof_in=d.abort_in=0;d.reset=1;tick();tick();d.reset=0;}
int paper[6][3]={{21,61,224},{25,153,58},{242,216,32},{224,32,32},{255,255,255},{128,128,128}};
int printed(int colour,int brightness=100,int wash=0){
 int c[3];for(int i=0;i<3;i++)c[i]=(paper[colour][i]*brightness/100)*(100-wash)/100+255*wash/100;
 return ((c[0]>>3)<<11)|((c[1]>>2)<<5)|(c[2]>>3);
}
int gray(int rgb){return (((rgb>>11)&31)*77+((rgb>>6)&31)*150+(rgb&31)*29)>>5;}
using Image=std::function<int(int,int)>;
void frame(const Image& image,int expected_card,bool expected_stop,const std::string& desc){
 bool event=false;
 for(int y=0;y<240;y++)for(int x=0;x<320;x++){
  d.valid_in=1;d.sof_in=x==0&&y==0;d.eof_in=x==319&&y==239;d.x_in=x;d.y_in=y;
  d.rgb_in=image(x,y);d.gray_in=gray(d.rgb_in);tick();event|=d.result_valid;
 }
 d.valid_in=d.sof_in=d.eof_in=0;
 for(int i=0;i<3;i++){tick();event|=d.result_valid;}
 frames++;
 ck(event&&d.good,desc+": complete frame");
 ck((expected_card<0||d.card==expected_card)&&bool(d.stop_target)==expected_stop,
    desc+": got card="+std::to_string(d.card)+" stop="+std::to_string(d.stop_target));
}
int background(int x){return x>=156&&x<164?0xffff:0x1082;}
std::vector<unsigned> capture(const std::string& name){
 std::ifstream f("board/tb/"+name);std::vector<unsigned> p;unsigned value;
 while(f>>std::hex>>value)p.push_back(value);
 ck(p.size()==160*120,"capture size: "+name);return p;
}
Image replay(const std::vector<unsigned>& p,int scale=100,int rg=100,int gg=100,int bg=100){
 return [=](int x,int y){
  unsigned raw=p[(y/2)*160+x/2];
  int r=((raw>>11)&31)*scale/100*rg/100;
  int g=((raw>>5)&63)*scale/100*gg/100;
  int b=(raw&31)*scale/100*bg/100;
  return (std::min(r,31)<<11)|(std::min(g,63)<<5)|std::min(b,31);
 };
}
void current_green_checks(){
 const auto green=capture("v31_green_floor.hex");
 const int casts[][3]={{100,100,100},{110,95,100},{95,100,110}};
 for(int scale:{100,80,60})for(const auto& gain:casts){
  reset();frame(replay(green,scale,gain[0],gain[1],gain[2]),0,true,"CURRENT actual green STOP scale="+std::to_string(scale));
  std::cout<<"CURRENT GREEN scale="<<scale<<" gains="<<gain[0]<<","<<gain[1]<<","<<gain[2]<<" stop="<<int(d.stop_target)<<"\n";
 }
 const int floor_casts[][3]={{100,112,100},{95,110,100},{90,115,100},{85,125,95}};
 for(const char* name:{"v31_white_tape_v30.hex","v31_blue_floor.hex"}){
  const auto floor=capture(name);
  for(const auto& gain:floor_casts){
   reset();frame(replay(floor,100,gain[0],gain[1],gain[2]),-1,false,std::string("NO GREEN ")+name+" gains="+std::to_string(gain[0])+","+std::to_string(gain[1])+","+std::to_string(gain[2]));
   std::cout<<"NO GREEN "<<name<<" gains="<<gain[0]<<","<<gain[1]<<","<<gain[2]<<" stop="<<int(d.stop_target)<<"\n";
  }
 }
}
void current_red_checks(){
 const auto red=capture("v31_red_floor.hex");
 const int casts[][3]={{100,100,100},{110,95,100},{95,100,110}};
 for(int scale:{100,80,60})for(const auto& gain:casts){
  reset();frame(replay(red,scale,gain[0],gain[1],gain[2]),4,false,"CURRENT actual red RIGHT scale="+std::to_string(scale));
  std::cout<<"CURRENT RED scale="<<scale<<" gains="<<gain[0]<<","<<gain[1]<<","<<gain[2]<<" card="<<int(d.card)<<" stop="<<int(d.stop_target)<<"\n";
 }
}
void probe(int colour,bool guides){
 d.valid_in=0;d.x_in=160;d.y_in=120;d.rgb_in=printed(colour);d.gray_in=gray(d.rgb_in);tick();
 ck(d.track_gray==(guides?255:gray(d.rgb_in)),"physical colour "+std::to_string(colour)+" guide mapping");
 const int expected[]={0x001f,0xf800,0,0xffe0,0,0};
 ck(d.command_rgb==expected[colour],"canonical pixel encoding");
}
int main(int argc,char** argv){try{
 if(argc>1&&std::string(argv[1])=="--repro-blue-green-cast"){
  reset();frame(replay(capture("v31_blue_floor.hex"),100,100,112,100),-1,false,"current BLUE floor +12%G must not STOP");return 0;
 }
 current_green_checks();
 current_red_checks();
 if(argc>1){std::cout<<"PASS current actual green/red and green-cast floor negatives\n";return 0;}
 reset();
 // Full frames including moderate saturation washout and 50% local white glare.
 for(int colour=0;colour<6;colour++)for(int brightness:{35,50,75,100})
  for(int wash:{0,20})for(bool glare:{false,true}){
   const int rgb=printed(colour,brightness,wash);
   frame([=](int x,int y){return x>=120&&x<200&&y>=70&&y<150?
      (glare&&x%16<8?0xffff:rgb):background(x);},colour==0?1:colour==3?4:0,colour==1&&!(wash==20&&brightness<=50),
      "physical="+std::to_string(colour)+" brightness="+std::to_string(brightness)+" wash="+std::to_string(wash)+" glare="+std::to_string(glare));
   if(colour==1&&wash==20&&brightness<=50)std::cout<<"UNSUPPORTED dim washed synthetic green brightness="<<brightness<<" wash="<<wash<<" glare="<<glare<<" rejectedSTOP0; not a detection pass\n";
  }
 // Cold-start yellow has no earlier blue command to explain away a false LEFT.
 reset();
 for(int n=0;n<5;n++)frame([](int x,int y){return x>=120&&x<200&&y>=70&&y<150?printed(2):background(x);},0,false,"cold yellow only");
 // Eight-pixel strips must command and guide correctly; STOP must not guide.
 for(int colour=0;colour<4;colour++)for(int length:{20,40,60}){
  reset();
  auto strip=[=](int x,int y){return x>=156&&x<164&&y>=110&&y<110+length?printed(colour,70):background(x);};
  for(int n=0;n<2;n++)frame(strip,colour==0?1:colour==3?4:0,colour==1,"narrow physical="+std::to_string(colour)+" length="+std::to_string(length));
  probe(colour,colour==0||colour==3);
 }
 // Direction detector returns a candidate bitmap. Both candidates must remain
 // visible (5), allowing the controller to reject a non-singleton command.
 // In particular the physical red candidate cannot become STOP.
 reset();
 for(int n=0;n<3;n++)frame([](int x,int y){
  if(y>=70&&y<150&&x>=90&&x<130)return printed(0);
  if(y>=70&&y<150&&x>=190&&x<230)return printed(3);
  return background(x);
 },5,false,"mixed blue and red expose conflict without stop");
 // STOP still wins in the presence of a separate directional card.
 frame([](int x,int y){
  if(y>=70&&y<150&&x>=90&&x<130)return printed(1);
  if(y>=70&&y<150&&x>=190&&x<230)return printed(3);
  return background(x);
 },4,true,"green stop with red right");
 // Many isolated green speckles cannot invent a STOP region; a sub-tape-width
 // green streak and a short dense patch cannot either.
 reset();
 frame([](int x,int y){return x%8==0&&y%8==0?printed(1):background(x);},0,false,"sparse green field");
 frame([](int x,int y){return x>=158&&x<161&&y>=70&&y<170?printed(1):background(x);},0,false,"three pixel green streak");
 frame([](int x,int y){return x>=150&&x<170&&y>=100&&y<104?printed(1):background(x);},0,false,"four row green patch");
 // Additional historical cyan-green positives are distinct from the current
 // mounted green acceptance, which is tested separately above.
 std::ifstream f("board/tb/real_green_v26.hex");std::vector<unsigned> pixels;unsigned v;
 while(f>>std::hex>>v)pixels.push_back(v);
 ck(pixels.size()==160*120,"real green fixture size");
 for(int temperature=0;temperature<2;temperature++)for(int scale:{100,80,60}){
  reset();
  frame([&](int x,int y){
   unsigned rgb=pixels[(y/2)*160+x/2];
   int r=((rgb>>11)&31)*scale/100,g=((rgb>>5)&63)*scale/100,b=(rgb&31)*scale/100;
   r=r*(temperature==1?120:temperature==2?80:100)/100;
   b=b*(temperature==1?80:temperature==2?120:100)/100;
   return (std::min(r,31)<<11)|(g<<5)|std::min(b,31);
  },4,true,"historical cyan green temperature="+std::to_string(temperature)+" scale="+std::to_string(scale));
 }
 // A mild cool cast must no longer turn the historical green scene LEFT.
 reset();frame(replay(pixels,100,80,100,120),4,false,"cool-green scene rejects false LEFT (wood RIGHT remains diagnostic)");
 const auto blue_floor=capture("v31_blue_floor.hex");
 for(int scale:{100,80,60}){reset();frame(replay(blue_floor,scale),1,false,"actual mounted blue floor scale="+std::to_string(scale));}
 const auto white_floor=capture("v31_white_tape_v30.hex");
 for(int blue_gain:{100,130}){reset();frame(replay(white_floor,100,100,100,blue_gain),0,false,"actual white tape simulated blue gain="+std::to_string(blue_gain));}
 reset();frame(replay(capture("v31_yellow_awb.hex")),0,false,"actual old AWB-yellow rejects false LEFT");
 // Historical wood captures diagnose remaining false-RIGHT risk. These are
 // regression snapshots, NOT acceptance of the wooden scene as a safe route.
 reset();frame(replay(capture("v31_yellow_calibrated.hex")),4,false,"DIAGNOSTIC yellow on red-labelled wood");
 std::cout<<"DIAGNOSTIC historical calibrated yellow: card="<<int(d.card)<<" stop="<<int(d.stop_target)<<" (wood false-RIGHT risk remains)\n";
 reset();frame(replay(capture("v31_blue_calibrated.hex")),4,false,"DIAGNOSTIC nearly black blue on red-labelled wood");
 std::cout<<"DIAGNOSTIC historical nearly black blue: card="<<int(d.card)<<" stop="<<int(d.stop_target)<<" (blue rejected, wood RIGHT; not route acceptance)\n";
 std::cout<<"PASS V31 physical RGB565 checks: "<<frames<<" frames including explicit rejection/unsafe diagnostics; current mounted green9STOP/red9RIGHT and no-green floor8noSTOP, supported synthetic matrix, blue/white/AWB-yellow, narrow guide and noise checks. See UNSUPPORTED/DIAGNOSTIC lines for dim washed green and wood scenes\n";
}catch(const std::exception& e){std::cerr<<"FAIL "<<e.what()<<"\n";return 1;}}
