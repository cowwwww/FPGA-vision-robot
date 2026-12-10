`timescale 1ns/1ps
// Use the actual board mux, card turn output, safety latch and chassis transport.
// Inject upstream data/status so this check does not depend on camera stimuli.
module test_v21_board_mode;
 logic clk=0;
 always #10ns clk=~clk;
 logic [3:0] key=4'b1110;
 logic [9:0] sw=10'b1100000001;
 logic soft_inhibit=0,stream_fault=0,cfg_good=1;
 logic [6:0] hex0;
 wire [35:0] gpio;
 assign gpio[23:21]=3'b000;
 localparam time UART_BIT=434*20ns;
 localparam string STOP_PACKET="{\"T\":11,\"L\":0,\"R\":0}";
 localparam string START_PACKET="{\"T\":11,\"L\":78,\"R\":75}";
 string rx_line="",last_line="";
 robot_board dut(.CLOCK_50(clk),.KEY(key),.SW(sw),.LEDR(),.HEX0(hex0),
  .HEX1(),.HEX2(),.HEX3(),.HEX4(),.HEX5(),.GPIO_1(gpio),.IRDA_RXD(1'b1),
  .VGA_CLK(),.VGA_HS(),.VGA_VS(),.VGA_BLANK_N(),.VGA_SYNC_N(),.VGA_R(),.VGA_G(),.VGA_B());

 always @(negedge gpio[31]) begin
  byte unsigned rx_byte;
  #(UART_BIT/2);
  assert(!gpio[31]) else $fatal(1,"UART false start bit");
  for(integer bit_index=0;bit_index<8;bit_index=bit_index+1) begin
   #(UART_BIT);
   rx_byte[bit_index]=gpio[31];
  end
  #(UART_BIT);
  assert(gpio[31]) else $fatal(1,"UART stop bit missing");
  if(rx_byte==8'h0a)begin
   last_line=rx_line;
   rx_line="";
  end else rx_line={rx_line,rx_byte};
 end

 task automatic cycles(input integer count);
  repeat(count) @(negedge clk);
 endtask

 task automatic expect_route(input logic card, stop, input logic signed [15:0] l,r);
  cycles(8);
  assert(dut.mission_enabled==card && dut.transport_inhibit==stop &&
         dut.drive_left==l && dut.drive_right==r)
   else $fatal(1,"SW=%b route=%b stop=%b drive=%0d/%0d",sw,dut.mission_enabled,
    dut.transport_inhibit,dut.drive_left,dut.drive_right);
 endtask

 task automatic expect_packet(input logic zero);
  for(integer i=0;i<2200000;i=i+1) begin
   @(negedge clk);
   if(dut.packet_done && dut.packet_zero==zero) begin
    assert((last_line==STOP_PACKET)==zero)
     else $fatal(1,"packet flag disagrees with UART line %s",last_line);
    return;
   end
  end
  $fatal(1,"SW=%b missing completed packet with zero=%b",sw,zero);
 endtask

 task automatic expect_next_line(input string expected);
  for(integer i=0;i<250000;i=i+1) begin
   @(negedge clk);
   if(dut.packet_done) begin
    assert(last_line==expected && dut.packet_zero==(expected==STOP_PACKET))
     else $fatal(1,"next completed UART line %s, expected %s",last_line,expected);
    return;
   end
  end
  $fatal(1,"next UART line was delayed, expected %s",expected);
 endtask

 task automatic release_stop;
  key[2]=0;
  cycles(8);
  key[2]=1;
  assert(!dut.stopped) else $fatal(1,"KEY2 did not release stop latch");
 endtask

 initial begin
  force dut.cfg_sync = cfg_good ? 2'b11:2'b00;
  force dut.motor_left = 16'sd80;
  force dut.motor_right = 16'sd64;
  force dut.inhibited = soft_inhibit;
  force dut.core.corner_stream_bad = stream_fault;
  force dut.mission_age = 23'd0;
  // Force the card FSM's valid chosen-right turn state. Its real output
  // decoder still checks mission enable, stopped, and fault.
  force dut.game.state = 4'd3;
  force dut.game.choice = 3'd4;
  cycles(12);
  key[0]=1;
  cycles(12);
  release_stop();

  expect_route(0,0,80,64);
  expect_packet(0);
  assert(last_line==START_PACKET) else $fatal(1,"startup PWM was not on UART: %s",last_line);
  // Stop during the second boosted packet. It must finish as valid JSON;
  // the immediately following packet must be zero, even though drive remains nonzero.
  @(negedge gpio[31]);
  key[1]=0;
  expect_next_line(START_PACKET);
  expect_next_line(STOP_PACKET);
  assert(dut.stopped) else $fatal(1,"KEY1 did not latch stop");
  key[1]=1;
  release_stop();
  sw[0]=1;
  expect_route(0,0,80,64);
  sw[4]=1;
  expect_route(0,0,80,64);
  sw[0]=0;
  sw[4]=0;
  soft_inhibit=1;
  expect_route(1,0,180,-180);
  expect_packet(0);
  stream_fault=1;
  expect_route(1,1,0,0);
  expect_packet(1);
  stream_fault=0;
  sw[8]=0;
  expect_route(0,1,80,64);
  soft_inhibit=0;
  expect_route(0,0,80,64);
  stream_fault=1;
  expect_route(0,1,80,64);
  stream_fault=0;
  cfg_good=0;
  expect_route(0,1,80,64);
  cfg_good=1;
  sw[4]=0;
  expect_route(0,1,80,64);
  release_stop();
  expect_route(0,0,80,64);
  expect_packet(0);
  sw[8]=1;sw[0]=0;sw[4]=1;cycles(8);
  force dut.mission_features=9'b000011000;
  repeat(4) @(posedge clk);
  assert(dut.stopped && dut.transport_inhibit) else $fatal(1,"red must latch stop");
  sw[4]=1;
  repeat(6) @(posedge clk);
  assert(hex0==7'b0000010) else $fatal(1,"red must display 6 on card page");
  release dut.mission_features;
  sw[4]=0;
  sw[9]=0;
  expect_route(1,1,0,0);
  assert(hex0==7'b0000010) else $fatal(1,"default HEX0 should show stopped state 6");
  expect_packet(1);
  force dut.mission_mail_valid=1;
  force dut.image_mm_bcd=24'h001234;
  force dut.mission_features=9'b100010000;
  cycles(4);
  assert(dut.digits[23:8]==16'h1234 && dut.HEX1==7'b0101111 && dut.stopped)
    else $fatal(1,"stopped yellow preview and visual distance");
  force dut.mission_features=9'b010010000;cycles(4);
  assert(dut.HEX1==7'b1111111 && !dut.red_stop) else $fatal(1,"retired green must not advertise a direction or trigger red");
  // V27: a held start request survives a brief stop, and clears the mission fault state.
  release dut.game.state;
  force dut.mission_fault=0;
  force dut.feature_valid=0;
  sw[9]=1;key[2]=0;
  force dut.mission_features=9'b000011000;cycles(10);
  assert(dut.stopped)else $fatal(1,"red still has priority over held KEY2");
  force dut.mission_features=9'b000010000;cycles(10);
  assert(!dut.stopped && dut.game.state==0)else $fatal(1,"held KEY2 must restart without a second press");
  key[1]=0;cycles(10);
  assert(dut.stopped)else $fatal(1,"KEY1 stop priority");
  key[2]=1;key[1]=1;cycles(10);
  assert(dut.stopped)else $fatal(1,"releasing keys cannot auto-start");
  key[2]=0;cycles(10);assert(!dut.stopped)else $fatal(1,"fresh KEY2 start");
  sw[9]=0;cycles(10);assert(dut.stopped)else $fatal(1,"SW9 master stop priority");
  $display("PASS V27 held KEY2, task reset, red/KEY1/SW9 priority, no start on key release");
  $display("PASS V21 actual board routing and UART startup PWM with next-packet stop priority");
  $finish;
 end
endmodule
