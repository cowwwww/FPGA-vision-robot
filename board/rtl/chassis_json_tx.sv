// PWM JSON and UART follow Ed Major Project Resources, chassis V2026.2.
// Keep whole packets and send a stop as soon as the current packet ends.
// Reset is power-on only. Board reset uses inhibit so stops still go out.
// PWM calibration is approximate; measure it on this robot and battery.
module chassis_json_tx #(
 parameter integer CLKS_PER_BIT=434,PERIOD_CLKS=10000000,MAX_MMPS=100,
 parameter integer LINEAR_FROM_MIN=0,START_PWM=0,START_PACKETS=0,REARM_PACKETS=5,
 parameter integer PWM_DEADBAND=15,MMPS_PER_PWM_X10=53,MIN_RUN_PWM=24,MAX_PWM=60,PWM_LOAD_BOOST=0,MIN_TURN_PWM=0
)(
 input logic clk,reset,inhibit,
 input logic signed [15:0] left,right,
 output logic tx,busy,packet_done,packet_zero,
 output logic signed [15:0] sent_left_mmps,sent_right_mmps
);
 localparam integer LEN=27,TW=$clog2(PERIOD_CLKS+1);
 localparam logic [2:0] SYNC=0,WAIT_SYNC=1,IDLE=2,SEND=3,DRAIN=4,PREPARE=5,SCALE=6,BOOST=7;
 logic [2:0] state;
 logic [LEN*8-1:0] payload;
 logic [5:0] remaining;
 logic [TW-1:0] timer;
 logic stop_pending,previous_inhibit,active_zero,ready,valid;
 logic [7:0] data;
 logic signed [15:0] saved_left,saved_right,active_left_mmps,active_right_mmps;
 logic signed [9:0] base_left_pwm,base_right_pwm,drive_left_pwm,drive_right_pwm;
 localparam integer KW=$clog2(START_PACKETS+2),ZW=$clog2(REARM_PACKETS+1);
 logic [KW-1:0] kick_packets;
 logic [ZW-1:0] rest_packets;
 integer start_l,start_r,start_min,start_max,start_lift;
 wire saved_running=base_left_pwm!=0 || base_right_pwm!=0;
 wire saved_turning=is_turning(saved_left,saved_right);
 // Constant tables avoid a divider in the control path.
 function automatic [2047:0] make_pwm_table();
  integer i,target,pwm;
  begin
   make_pwm_table='0;
   for(i=0;i<256;i=i+1)begin
    target=i*MAX_MMPS/255;
    pwm=target==0 ? 0:PWM_DEADBAND+(target*10+MMPS_PER_PWM_X10/2)/MMPS_PER_PWM_X10;
    if(pwm>0)begin
     if(LINEAR_FROM_MIN!=0)pwm=MIN_RUN_PWM+(target*10+MMPS_PER_PWM_X10/2)/MMPS_PER_PWM_X10;
     else pwm=pwm+PWM_LOAD_BOOST;
    end
    if(pwm>0 && pwm<MIN_RUN_PWM)pwm=MIN_RUN_PWM;
    if(pwm>MAX_PWM)pwm=MAX_PWM;
    make_pwm_table[i*8+:8]=8'(pwm);
   end
  end
 endfunction
 localparam logic [2047:0] PWM_TABLE=make_pwm_table();
 function automatic logic signed [9:0] to_pwm(input logic signed [15:0] command,input logic turning);
  integer value;
  logic [7:0] mag,pwm;
  begin
   value=int'(command);if(value>255)value=255;if(value< -255)value=-255;
   mag=8'(value<0 ? -value:value);pwm=PWM_TABLE[mag*8+:8];
   if(turning && pwm!=0 && int'(pwm)<MIN_TURN_PWM)pwm=8'(MIN_TURN_PWM);
   // Plain signed arithmetic: Quartus 18.1 rejects a unary minus before a cast.
   to_pwm=value<0 ? 10'sd0-$signed({2'b00,pwm}):$signed({2'b00,pwm});
  end
 endfunction
 // A finite breakaway burst lifts both wheels by the SAME amount. This
 // preserves steering difference, direction and deliberate zero-wheel commands.
 // Rearm requires consecutive all-zero packets, not a sign change or noise.
 always_comb begin
  start_l=int'(base_left_pwm);if(start_l<0)start_l=-start_l;
  start_r=int'(base_right_pwm);if(start_r<0)start_r=-start_r;
  start_max=start_l>start_r ? start_l:start_r;
  start_min=start_l==0 ? start_r:(start_r==0 ? start_l:(start_l<start_r ? start_l:start_r));
  start_lift=0;
  if(START_PACKETS>0 && !inhibit && !stop_pending && saved_running &&
     (kick_packets!=0 || rest_packets>=ZW'(REARM_PACKETS)))begin
   start_lift=START_PWM-start_min;
   if(start_lift<0)start_lift=0;
   if(start_lift>MAX_PWM-start_max)start_lift=MAX_PWM-start_max;
  end
 end
 function automatic logic signed [9:0] drive_pwm(input logic signed [9:0] raw_pwm,input integer lift);
  begin
   drive_pwm=raw_pwm==0 ? 10'sd0:(raw_pwm<0 ? raw_pwm-10'(lift):raw_pwm+10'(lift));
  end
 endfunction
 // Decimal digits and speed estimates are constant tables too: dividing in the
 // PREPARE cycle gave CLOCK_50 setup slack -50 ns (same fix as the V2 m/s path).
 function automatic [3071:0] make_decimal_table();
  integer i;
  begin
   make_decimal_table='0;
   for(i=0;i<256;i=i+1)make_decimal_table[i*12+:12]={4'(i/100),4'((i/10)%10),4'(i%10)};
  end
 endfunction
 localparam logic [3071:0] DECIMAL_TABLE=make_decimal_table();
 function automatic [4095:0] make_mmps_table();
  integer i;
  begin
   make_mmps_table='0;
   for(i=1;i<256;i=i+1)make_mmps_table[i*16+:16]=16'((i-PWM_DEADBAND)*MMPS_PER_PWM_X10/10);
  end
 endfunction
 localparam logic [4095:0] MMPS_TABLE=make_mmps_table();
 function automatic logic signed [15:0] to_mmps(input logic signed [9:0] pwm);
  logic [7:0] a;
  logic signed [15:0] estimate;
  begin
   a=8'(pwm<0 ? 10'sd0-pwm:pwm);
   estimate=$signed(MMPS_TABLE[a*16+:16]);
   to_mmps=pwm<0 ? 16'sd0-estimate:estimate;
  end
 endfunction
 // From the teacher's chassis_drive.sv. Skip unused sign and digit bytes.
 function automatic logic [31:0] wheel_text(input logic signed [9:0] v);
  logic [7:0] a,d2,d1,d0;
  logic [11:0] digits;
  begin
   a=8'(v<0 ? 10'sd0-v:v);
   digits=DECIMAL_TABLE[a*12+:12];
   d2={4'b0,digits[11:8]};d1={4'b0,digits[7:4]};d0={4'b0,digits[3:0]};
   wheel_text={v<0 ? 8'h2d:8'h00,
     d2!=0 ? 8'h30+d2:8'h00,
     (d2!=0 || d1!=0) ? 8'h30+d1:8'h00,8'h30+d0};
  end
 endfunction
 function automatic logic is_turning(input logic signed [15:0] l,r);
  is_turning=((l<0 && r>0) || (l>0 && r<0)) && to_pwm(l,1'b0)!=0 && to_pwm(r,1'b0)!=0;
 endfunction
 function automatic logic [LEN*8-1:0] make_packet(input logic signed [9:0] l,r);
  begin
  make_packet={"{\"T\":11,\"L\":",wheel_text(l),",\"R\":",wheel_text(r),"}\n"};
  end
 endfunction
 always_comb begin
  data=state==SYNC ? 8'h0a:payload[LEN*8-1-:8];
  valid=state==SYNC || (state==SEND && remaining!=0 && data!=0);
  busy=state!=IDLE;
 end
 course_uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) serial(
  .clk,.rst(reset),.valid,.data_tx(data),.ready,.uart_out(tx));
 initial begin
  if(MAX_MMPS<1 || MAX_MMPS>500 || PERIOD_CLKS<2 || MMPS_PER_PWM_X10<1 ||
     START_PACKETS<0 || REARM_PACKETS<1 || START_PWM<0 || START_PWM>MAX_PWM ||
     MIN_TURN_PWM<0 || MIN_TURN_PWM>MAX_PWM || PWM_DEADBAND<0 || MIN_RUN_PWM<=PWM_DEADBAND || MAX_PWM<MIN_RUN_PWM || MAX_PWM>255 ||
     (MAX_PWM-PWM_DEADBAND)*MMPS_PER_PWM_X10>5000) $fatal(1,"invalid chassis limits");
 end
 always_ff @(posedge clk) begin
  packet_done<=0;
  if(reset) begin
   kick_packets<=0;rest_packets<=ZW'(REARM_PACKETS);
   state<=SYNC;payload<=0;remaining<=0;timer<=TW'(PERIOD_CLKS);
   saved_left<=0;saved_right<=0;active_left_mmps<=0;active_right_mmps<=0;
   base_left_pwm<=0;base_right_pwm<=0;drive_left_pwm<=0;drive_right_pwm<=0;
   sent_left_mmps<=0;sent_right_mmps<=0;
   stop_pending<=1;previous_inhibit<=1;active_zero<=1;packet_zero<=1;packet_done<=0;
  end else begin
   previous_inhibit<=inhibit;
   if(timer<TW'(PERIOD_CLKS))timer<=timer+1'b1;
   case(state)
    SYNC: if(ready)state<=WAIT_SYNC;
    WAIT_SYNC: if(ready)state<=IDLE;
    IDLE: if(stop_pending || (inhibit && !previous_inhibit) || timer>=TW'(PERIOD_CLKS)) begin
     saved_left<=left;saved_right<=right;state<=SCALE;
    end
    // Keep lookup, common-mode boost, and decimal formatting in separate
    // cycles. The original combined path exceeded the 20 ns clock period.
    // PREPARE still checks live/latched stop after all arithmetic stages.
    SCALE: begin
     base_left_pwm<=to_pwm(saved_left,saved_turning);
     base_right_pwm<=to_pwm(saved_right,saved_turning);
     state<=BOOST;
    end
    BOOST: begin
     drive_left_pwm<=drive_pwm(base_left_pwm,start_lift);
     drive_right_pwm<=drive_pwm(base_right_pwm,start_lift);
     state<=PREPARE;
    end
    PREPARE: begin
     if(inhibit || stop_pending || !saved_running)begin
      kick_packets<=0;
      if(rest_packets<ZW'(REARM_PACKETS))rest_packets<=rest_packets+1'b1;
     end else begin
      rest_packets<=0;
      if(START_PACKETS>0 && rest_packets>=ZW'(REARM_PACKETS))kick_packets<=KW'(START_PACKETS-1);
      else if(kick_packets!=0)kick_packets<=kick_packets-1'b1;
     end
     active_left_mmps<=(inhibit || stop_pending) ? 16'sd0:to_mmps(drive_left_pwm);
     active_right_mmps<=(inhibit || stop_pending) ? 16'sd0:to_mmps(drive_right_pwm);
     payload<=make_packet((inhibit || stop_pending) ? 10'sd0:drive_left_pwm,
                          (inhibit || stop_pending) ? 10'sd0:drive_right_pwm);
     active_zero<=(inhibit || stop_pending) ||
                  (drive_left_pwm==0 && drive_right_pwm==0);
     remaining<=6'(LEN);timer<=0;state<=SEND;
     if(inhibit || stop_pending)stop_pending<=0;
    end
    SEND: if(ready && remaining!=0) begin
     payload<=payload<<8;remaining<=remaining-1'b1;
     if(remaining==1)state<=DRAIN;
    end
    DRAIN: if(ready) begin
     state<=IDLE;packet_done<=1;packet_zero<=active_zero;
     sent_left_mmps<=active_left_mmps;sent_right_mmps<=active_right_mmps;
    end
    default:state<=SYNC;
   endcase
   if(inhibit && !previous_inhibit)stop_pending<=1;
  end
 end
endmodule

