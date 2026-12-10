localparam real MISSION_MAX_S=8.0;
`define PROBE (SW[0] ? dut.robot.nav_state : dut.robot.card_state)
bit started=0;
integer tick_count=0;
string scenario="straight";
real goal_time=-1;
real start_x,start_y;
task automatic mission_start();
 if($value$plusargs("case=%s",scenario));
 target=world.find("finish");
 start_x=chassis.x_m;start_y=chassis.y_m;
endtask
task automatic mission_tick();
 tick_count++;
 if(dut.robot.stopped && dut.robot.red_stop && goal_time<0)goal_time=t_now();
 if(tick_count%10==0)begin
  $display("[board] t=%0.2f card=%0d nav=%0d rows=%b frame_good=%b motor=%0d,%0d",t_now(),dut.robot.card_state,dut.robot.nav_state,dut.robot.row_valid,dut.robot.frame_good,dut.robot.drive_left,dut.robot.drive_right);
  $fflush();
 end
 if(!started && dut.robot.cfg_sync[1] && !dut.robot.mission_fault)begin
  KEY[2]=0;started=1;
 end else KEY[2]=1;
endtask
function automatic bit mission_done();
 return (!SW[0] && dut.robot.card_state==6) || world.crashes()>0 ||
  (goal_time>=0 && t_now()-goal_time>0.5);
endfunction
task automatic mission_end();
 check(world.crashes()==0,"robot did not collide");
 check(SW[0] || dut.robot.card_state!=6,"controller did not fail");
 check(started,"camera ready; start button pressed");
 if(scenario=="straight")begin
  check(SW[0] && dut.robot.nav_state==1,"line follower active");
  check(chassis.x_m-start_x>0.25,"robot moved at least 25 cm forwards");
  check(absr(chassis.y_m-start_y)<0.08,"robot stayed within 8 cm of the straight line");
 end else if(scenario=="red_stop")begin
  check(goal_time>=0 && dut.robot.stopped,"red marker latched stop");
  check(absr(chassis.v_left)<0.005 && absr(chassis.v_right)<0.005,"robot stopped at red marker");
 end else if(scenario=="no_line")begin
  check(absr(chassis.x_m-start_x)<0.005 && absr(chassis.y_m-start_y)<0.005,"robot stayed still without a line");
 end else if(scenario=="curve_left" || scenario=="curve_right")begin
  check(goal_time>=0 && dut.robot.stopped,"robot finished both bends and stopped at red marker");
  check(chassis.x_m>1.6 && absr(absr(chassis.y_m)-1.2)<0.12,"robot reached the straight after both bends");
 end
endtask
