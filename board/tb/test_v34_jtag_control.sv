`timescale 1ns/1ps
// Catches stale JTAG replay, lost-cable holds, physical-stop resurrection,
// malformed commands, and forward fallback after a bounded reverse.
module test_v34_jtag_control;
 logic clk=0;
 always #5 clk=~clk;
 logic power_reset=1,physical_stop=0,master_enable=1,stop_request=0;
 logic camera_fault=0,hard_inhibited=1,stopped=1,local_release=0;
 logic [31:0] source=0;
 wire [3:0] virtual_keys,error_code;
 wire manual_hold,reverse_active,stop_pulse,release_pulse,busy;
 wire [7:0] reverse_speed,ack_seq;
 wire [31:0] last_word;
 integer stops=0,releases=0;
 jtag_control #(.CLKS_PER_MS(4)) dut(.*);
 always @(posedge clk) begin
  if(power_reset || stop_pulse || physical_stop || !master_enable || stop_request)stopped<=1;
  else if(release_pulse || virtual_keys[2])stopped<=0;
  if(stop_pulse)stops<=stops+1;
  if(release_pulse)releases<=releases+1;
 end
 always_comb hard_inhibited=stopped || camera_fault;
 task automatic cycles(input integer n);
  repeat(n)@(negedge clk);
 endtask
 task automatic commit(input logic [31:0] word);
  source={ack_seq,word[23:0]};cycles(4);
  source=word;cycles(4);
  assert(ack_seq==word[31:24] && last_word==word)else $fatal(1,"commit/echo failed %h",word);
 endtask
 task automatic finish_command;
  integer n;
  begin
   n=0;
   while(busy && n<5000)begin cycles(1);n=n+1;end
   assert(!busy)else $fatal(1,"finite command did not expire");
  end
 endtask
 initial begin
  cycles(4);power_reset=0;cycles(4);
  assert(!busy && !reverse_active && virtual_keys==0)else $fatal(1,"unsafe boot");
  // KEY3 must self release even if its source word is never cleared.
  commit(32'h01180200);
  assert(busy && virtual_keys==8 && error_code==0)else $fatal(1,"KEY3 missing");
  finish_command();cycles(20);
  assert(virtual_keys==0 && !busy && ack_seq==1)else $fatal(1,"same source retriggered");
  // A one-cycle new sequence is not a committed/stable command.
  source=32'h02140200;cycles(1);source=32'h01180200;cycles(5);
  assert(ack_seq==1 && virtual_keys==0)else $fatal(1,"unstable command accepted");
  // KEY2 has physical semantics: release at expiry does not stop the mission.
  commit(32'h02140200);finish_command();cycles(3);
  assert(!stopped && !manual_hold && error_code==0)else $fatal(1,"KEY2 expiry stopped mission");
  // STOP is exact: malformed trailing fields reject and stop.
  commit(32'h03000001);
  assert(error_code==1 && manual_hold && !busy)else $fatal(1,"malformed stop not fail-closed");
  cycles(2);assert(stopped)else $fatal(1,"invalid command did not stop");
  commit(32'h04130200);
  assert(error_code==1 && !busy)else $fatal(1,"multiple KEY bits accepted");
  commit(32'h05140000);
  assert(error_code==1 && !busy)else $fatal(1,"zero duration accepted");
  commit(32'h06200279);
  assert(error_code==1 && !busy)else $fatal(1,"excess reverse speed accepted");
  // Valid reverse owns routing and brakes before one internal release.
  commit(32'h07200220);
  assert(busy && manual_hold && !reverse_active && error_code==0)else $fatal(1,"reverse did not brake");
  cycles(390);assert(!reverse_active && stopped)else $fatal(1,"reverse brake too short");
  cycles(12);assert(reverse_active && reverse_speed==32 && releases==1)else $fatal(1,"reverse not released");
  finish_command();cycles(4);
  assert(manual_hold && stopped && !reverse_active && error_code==0)else $fatal(1,"reverse expiry resumed auto");
  cycles(200);assert(!busy && stopped && releases==1)else $fatal(1,"reverse source retriggered");
  // Active reverse must abort on a physical stop and stay stopped after release.
  commit(32'h08206420);cycles(405);
  assert(reverse_active)else $fatal(1,"second reverse missing");
  physical_stop=1;cycles(3);
  assert(!busy && !reverse_active && error_code==2 && manual_hold)else $fatal(1,"physical stop did not abort");
  physical_stop=0;cycles(30);assert(stopped && !busy)else $fatal(1,"stale reverse resumed");
  // A new explicit STOP clears aborted status, but keeps manual ownership.
  commit(32'h09000000);
  assert(error_code==0 && manual_hold && !busy)else $fatal(1,"explicit stop error");
  // Held remote KEY2 cannot resurrect movement after physical KEY1 release.
  commit(32'h0a146400);physical_stop=1;cycles(3);physical_stop=0;cycles(5);
  assert(virtual_keys==0 && error_code==2 && stopped && manual_hold)else $fatal(1,"stale KEY2 resurrected");
  // Teaching starts with SW9 already low, but a later SW9 falling edge revokes it.
  master_enable=0;cycles(3);commit(32'h0b140200);
  assert(virtual_keys==4 && error_code==0)else $fatal(1,"stopped teaching blocked");
  finish_command();master_enable=1;cycles(3);commit(32'h0c146400);
  master_enable=0;cycles(3);
  assert(virtual_keys==0 && !busy && error_code==2)else $fatal(1,"SW9 drop did not revoke KEY2");
  // Camera fault rejects reverse before releasing the core stop latch.
  master_enable=1;camera_fault=1;cycles(3);commit(32'h0d200220);
  assert(error_code==2 && !busy && manual_hold)else $fatal(1,"faulted reverse accepted");
  camera_fault=0;
  // KEY0 holds survive controller operation and retain the acknowledgment.
  commit(32'h0e110200);
  assert(virtual_keys==1 && manual_hold && busy)else $fatal(1,"KEY0 missing");
  finish_command();assert(ack_seq==14 && last_word==32'h0e110200 && manual_hold)else $fatal(1,"KEY0 reset control");
  // A fresh local start can exit manual ownership after a completed command.
  local_release=1;cycles(1);local_release=0;cycles(2);
  assert(!manual_hold)else $fatal(1,"local restart trapped by manual ownership");
  $display("PASS V34 finite JTAG commands, key semantics, reverse brake/expiry, replay and physical/fault stops");
  $finish;
 end
 initial begin #1000000;$fatal(1,"test timeout");end
endmodule
