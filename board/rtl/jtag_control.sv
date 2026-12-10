// Finite PC diagnostic commands over USB-Blaster JTAG. Reverse is started ONLY
// by opcode 2; navigation never requests it and no fault automatically reverses.
// Source: sequence[31:24], opcode[23:20], KEY mask[19:16], 10ms units[15:8],
// normalized reverse magnitude[7:0]. Host stages payload using the old sequence,
// then commits a different sequence. Identical words never retrigger.
// Opcode 0: exact STOP (all remaining fields zero).
// Opcode 1: exactly one KEY, duration 1..100, magnitude zero.
// Opcode 2: reverse, KEY mask zero, duration 1..100, magnitude 1..120.
// Every consumed sequence is echoed, including rejected commands: error 1 is
// malformed; error 2 is blocked/aborted. A new valid command clears the error.
// KEY expiry releases the key. Reverse expiry stops and retains manual ownership
// until a new explicit KEY2/local release; it can never fall back to following.
module jtag_control #(parameter integer CLKS_PER_MS=50000)(
 input logic clk,power_reset,physical_stop,master_enable,stop_request,
 input logic camera_fault,hard_inhibited,stopped,local_release,
 input logic [31:0] source,
 output logic [3:0] virtual_keys,error_code,
 output logic manual_hold,reverse_active,stop_pulse,release_pulse,busy,
 output logic [7:0] reverse_speed,ack_seq,
 output logic [31:0] last_word
);
 localparam integer TW=$clog2(CLKS_PER_MS*1000+1);
 localparam logic [1:0] IDLE=0,KEY_HOLD=1,BRAKE=2,REVERSE=3;
 logic [1:0] state,stable_count;
 logic [TW-1:0] remaining,reverse_ticks;
 logic [31:0] previous_source;
 logic previous_master,reverse_has_driven;
 wire master_fell=previous_master && !master_enable;
 wire cancel_motion=physical_stop || master_fell || stop_request;
 wire reverse_block=physical_stop || !master_enable || stop_request || camera_fault;
 wire reverse_busy=state==BRAKE || state==REVERSE;
 wire new_command=source==previous_source && stable_count>=1 && source[31:24]!=ack_seq;
 wire [3:0] opcode=source[23:20],key_mask=source[19:16];
 wire duration_valid=source[15:8]>=1 && source[15:8]<=100;
 wire one_key=key_mask==1 || key_mask==2 || key_mask==4 || key_mask==8;
 wire valid_command=(opcode==0 && source[19:0]==0) ||
  (opcode==1 && one_key && duration_valid && source[7:0]==0) ||
  (opcode==2 && key_mask==0 && duration_valid && source[7:0]>=1 && source[7:0]<=120);
 assign busy=state!=IDLE;
 assign reverse_active=state==REVERSE && !reverse_block;
 initial if(CLKS_PER_MS<1 || CLKS_PER_MS>1000000)$fatal(1,"invalid JTAG timer clock");
 always_ff @(posedge clk) begin
  if(power_reset)begin
   state<=IDLE;stable_count<=0;remaining<=0;reverse_ticks<=0;
   previous_source<=0;previous_master<=master_enable;reverse_has_driven<=0;
   virtual_keys<=0;error_code<=0;manual_hold<=0;reverse_speed<=0;
   stop_pulse<=0;release_pulse<=0;ack_seq<=0;last_word<=0;
  end else begin
   stop_pulse<=0;release_pulse<=0;
   previous_source<=source;previous_master<=master_enable;
   if(source!=previous_source)stable_count<=0;
   else if(stable_count<2)stable_count<=stable_count+1'b1;

   // Fresh local release may exit ownership only after a finite command ends.
   // The board supplies an edge, so an already-held KEY2 cannot resume forward.
   if(local_release && state==IDLE && master_enable && !cancel_motion)manual_hold<=0;
   if(state!=IDLE)begin
    if(remaining>1)remaining<=remaining-1'b1;
    else begin
     remaining<=0;
     case(state)
      KEY_HOLD:begin state<=IDLE;virtual_keys<=0;end
      BRAKE:begin
       state<=REVERSE;remaining<=reverse_ticks;release_pulse<=1;
       reverse_has_driven<=0;
      end
      REVERSE:begin state<=IDLE;stop_pulse<=1;manual_hold<=1;end
      default:state<=IDLE;
     endcase
    end
   end
   // The stopped core deliberately declares its camera age invalid. Wait for
   // its first fresh frame after release; hard_inhibited always gates motors.
   // Once movement is permitted, later integrity loss permanently aborts.
   if(state==REVERSE && !hard_inhibited && !stopped)reverse_has_driven<=1;
   if(reverse_busy && (reverse_block ||
      (state==REVERSE && reverse_has_driven && hard_inhibited)))begin
    state<=IDLE;remaining<=0;stop_pulse<=1;release_pulse<=0;
    manual_hold<=1;error_code<=2;reverse_has_driven<=0;
   end

   if(new_command)begin
    ack_seq<=source[31:24];last_word<=source;error_code<=0;
    state<=IDLE;virtual_keys<=0;remaining<=0;release_pulse<=0;
    reverse_has_driven<=0;
    // Replacing a reverse first latches STOP, even when the replacement is a key.
    if(reverse_busy)begin stop_pulse<=1;manual_hold<=1;end
    if(!valid_command)begin
     error_code<=1;manual_hold<=1;stop_pulse<=1;
    end else case(opcode)
     0:begin manual_hold<=1;stop_pulse<=1;end
     1:begin
      if(key_mask==4 && cancel_motion)begin
       error_code<=2;manual_hold<=1;stop_pulse<=1;
      end else begin
       state<=KEY_HOLD;virtual_keys<=key_mask;
       remaining<=TW'(int'(source[15:8])*10*CLKS_PER_MS);
       if(key_mask==1 || key_mask==2)begin manual_hold<=1;stop_pulse<=1;end
       else if(key_mask==4 && master_enable)manual_hold<=0;
      end
     end
     2:begin
      manual_hold<=1;stop_pulse<=1;
      if(reverse_block)error_code<=2;
      else begin
       state<=BRAKE;remaining<=TW'(100*CLKS_PER_MS);
       reverse_ticks<=TW'(int'(source[15:8])*10*CLKS_PER_MS);
       reverse_speed<=source[7:0];
      end
     end
     default:begin error_code<=1;manual_hold<=1;stop_pulse<=1;end
    endcase
   end

   // Real stops dominate commands. SW9 already low still permits KEY2 teaching;
   // its falling edge revokes an in-flight release and cannot resurrect it.
   if(cancel_motion)begin
    manual_hold<=1;stop_pulse<=1;release_pulse<=0;
    if((state==KEY_HOLD && virtual_keys[2]) || reverse_busy)begin
     if(!new_command)begin state<=IDLE;virtual_keys<=0;remaining<=0;error_code<=2;end
    end
   end
  end
 end
endmodule
