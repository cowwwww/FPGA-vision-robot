`timescale 1ns/1ps
module test_image_distance_display;
 logic clk=0,reset=1;
 logic signed [31:0] image_total_y=0;
 wire [23:0] millimetres_bcd;
 wire negative,saturated,updated;
 image_distance_display dut(.*);
 always #5 clk=~clk;
 integer checks=0;
 logic [31:0] rng=32'h4511;
 task automatic tick;
  @(posedge clk); #1;
 endtask
 task automatic check_value(input logic signed [31:0] y);
  longint magnitude,expected,actual;
  integer multiplier,digit;
  magnitude=$signed(y);
  if(magnitude<0)magnitude=-magnitude;
  // Independent full-precision reference, including the unsigned INT_MIN magnitude.
  expected=magnitude*194/100;
  actual=0;multiplier=1;
  for(integer i=0;i<6;i++)begin
   digit=(millimetres_bcd>>(4*i))&15;
   if(digit>9)$fatal(1,"Invalid BCD digit");
   actual+=digit*multiplier;multiplier*=10;
  end
  if(actual!=(expected>999999?999999:expected) || negative!=(y<0) || saturated!=(expected>999999))
   $fatal(1,"y=%0d expected=%0d actual=%0d negative=%0d saturated=%0d",y,expected,actual,negative,saturated);
  checks++;
 endtask
 task automatic wait_update;
  integer cycles;
  logic [23:0] old_bcd;
  logic old_negative,old_saturated;
  cycles=0;
  do begin
   old_bcd=millimetres_bcd;old_negative=negative;old_saturated=saturated;
   tick();cycles++;
   if(cycles>=100)$fatal(1,"Conversion timeout");
   if(!updated && {millimetres_bcd,negative,saturated}!={old_bcd,old_negative,old_saturated})
    $fatal(1,"Output changed before atomic publication");
  end while(!updated);
 endtask
 task automatic stable(input logic signed [31:0] y);
  image_total_y=y;wait_update();check_value(y);
 endtask
 initial begin
  tick();reset=0;
  stable(0);stable(1);stable(-1);stable(2);stable(-2);stable(3);stable(-3);
  stable(50);stable(-50);stable(100);stable(12345);stable(-12345);
  // 515463 pixels -> 999998 mm; 515464 pixels -> 1000000 mm, so clamp.
  stable(515462);stable(515463);stable(515464);stable(-515463);stable(-515464);
  stable(32'sh7fffffff);stable(32'sh80000000);
  for(integer i=0;i<2000;i++)begin
   rng=rng^(rng<<13);rng=rng^(rng>>17);rng=rng^(rng<<5);
   stable($signed(rng));stable($signed(rng%3000000)-1500000);
  end
  image_total_y=12345;tick();repeat(12)tick();image_total_y=-67890;
  wait_update();check_value(12345);wait_update();check_value(-67890);
  image_total_y=32'sh80000000;tick();repeat(25)tick();reset=1;tick();reset=0;stable(50);
  $display("PASS image_distance_display: %0d signed/zero/boundary/random/saturation, snapshot, reset checks",checks);
  $finish;
 end
endmodule
