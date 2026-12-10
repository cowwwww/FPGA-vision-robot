// Accelerated functional wrapper of the V31 physical-top control chain.
// 2 MHz * 39.984 ms = 79,968 cycles per teacher camera frame.
// Relative millisecond timers and UART command periods match the 50 MHz board.
module fast_top(
 input logic clk,reset,pixel_valid,sof,eof,release_event,range_sample,
 input logic [8:0] x,input logic [7:0] y,gray,
 input logic [15:0] rgb565,range_mm,
 output wire signed [15:0] left,right,
 output wire [3:0] state,nav_state,
 output wire [7:0] depth,visits,
 output wire stopped,
 output wire [2:0] rows,branches,card,pending,options,
 output wire [26:0] centres,
 output wire near_bar,good,inhibit,fault,
 output wire [31:0] corner_debug,
 output logic red_seen
);
 wire [53:0] cam_edges;wire [2:0] cam_rows;
 wire [7:0] track_gray,py;wire [8:0] px;
 wire [15:0] marker_rgb;wire pv,ps,pe,pa;
 marker_stream #(.COMMAND_MAP(1),.PIPELINE_LABEL(1)) stream(.clk,.reset,.valid_in(pixel_valid),.sof_in(sof),.eof_in(eof),.abort_in(1'b0),
  .x_in(x),.y_in(y),.gray_in(gray),.rgb_in(rgb565),.teach(1'b0),.slot(2'd0),.learned(),
  .edges(cam_edges),.valid_rows(cam_rows),.enable(1'b1),.pixel_valid(pv),.sof(ps),.eof(pe),.frame_abort(pa),
  .x(px),.y(py),.gray(),.track_gray,.marker_rgb);
 wire [255:0] snap;
 wire [2:0] junction;
 wire [3:0] game_state;
 wire signed [15:0] follow_left,follow_right,game_left,game_right;
 wire hard,core_inhibit,cdc_fault,feature_valid,frame_good,game_inhibit;
 wire [8:0] mission_features;
 wire [136:0] mission_packet;
 wire [127:0] cam_geometry;
 assign mission_features=mission_packet[8:0];
 wire mission_mail_valid,mission_mail_busy;
 wire red_stop=mission_features[4] && mission_features[3];
 robot_core #(.SETTLED_CORNER(1),.CORNER_CAPTURE_MIN_CYCLES(200000),.CORNER_SETTLE_CYCLES(400000),.CORNER_TRIM_CYCLES(160000),.FRAME_TIMEOUT(100000),.DISTANCE_TIMEOUT(600000),.CORNER_APPROACH_CYCLES(840000),
  .CORNER_MIN_CYCLES(700000),.CORNER_PIVOT_MAX_CYCLES(3800000),.CORNER_TIMEOUT_CYCLES(8000000),
  .FOLLOW_PROFILE(6),.BASE_SPEED(154),.ROBUST_LINE(1),.HOLD_FRAMES(2),.HOLD_CYCLES(200000),.ROW_FALLBACK(1)) core(
  .card_driving(game_state>=2),.hard_inhibited(hard),.cam_edges,.cam_rows,.clk,.cam_clk(clk),.arst(reset),
  .pixel_valid(pv),.sof(ps),.eof(pe),.frame_abort(pa),.gray(track_gray),.threshold(8'd0),.dark_line(1'b0),.x(px),.y(py),
  .stop_event(red_stop),.release_event,.bypass(1'b0),.sensor_required(1'b0),.distance_sample(range_sample),
  .distance_valid(1'b1),.distance_mm(range_mm),.motor_left(follow_left),.motor_right(follow_right),
  .inhibited(core_inhibit),.stopped,.cdc_fault,.nav_state,
  .debug_feature_valid(feature_valid),.debug_frame_good(frame_good),.debug_row_valid(rows),
  .debug_junction(junction),.debug_centroids(centres),.debug_counts(),.debug_frame_id(),.snap_results(snap));
 wire result_valid,cam_good,cam_red,cam_near;
 wire [2:0] cam_card,cam_branches;
 mission_vision #(.TILED_STOP(1),.BRANCH_GEOMETRY(1)) vision(.clk,.reset,.geometry_reset(release_event),.pixel_valid(pv),.sof(ps),.eof(pe),.frame_abort(pa),
  .gray(track_gray),.rgb565(marker_rgb),.x(px),.y(py),.thresholds({snap[7:0],snap[39:32],snap[71:64]}),
  .result_valid,.good(cam_good),.red_target(cam_red),.junction_near(cam_near),.branches(cam_branches),.branch_geometry(cam_geometry));
 direction_card #(.WIDE_ROI(1)) colors(.clk,.reset,.pixel_valid(pv),.sof(ps),.eof(pe),.frame_abort(pa),
  .x(px),.y(py),.rgb565(marker_rgb),.card(cam_card));
 logic overrun;
 always_ff @(posedge clk)if(reset)overrun<=0;else if(result_valid && mission_mail_busy)overrun<=1;
 cdc_mailbox #(.WIDTH(137)) mission_crossing(.src_clk(clk),.src_reset(reset),.src_valid(result_valid),
  .src_data({cam_geometry,cam_card,cam_near,cam_good,cam_red,cam_branches}),.src_busy(mission_mail_busy),
  .dst_clk(clk),.dst_reset(reset),.dst_accept(1'b1),.dst_data(mission_packet),.dst_valid(mission_mail_valid));
 logic [17:0] mission_age;
 always_ff @(posedge clk)
  if(reset)mission_age<=200000;
  else if(mission_mail_valid && mission_features[4])mission_age<=0;
  else if(mission_age<200000)mission_age<=mission_age+1'b1;
 assign fault=cdc_fault || overrun || (mission_mail_valid && !mission_features[4]) ||
  (hard && game_state!=0 && !stopped) || mission_age>=200000;
 wire [2:0] choice;
 card_maze #(.GUIDED_BRANCH(1),.PREPLACED(1),.SETTLED_CAPTURE(1),.TURN_MAX_MS(3500),.AXLE_ADVANCE_MS(300),.WAIT_ADVANCE_MS(490),.CLKS_PER_MS(2000)) game(
  .branch_geometry(mission_packet[136:9]),
  .clk,.reset(reset || release_event),.enable(1'b1),.stopped,.fault,
  .frame_event(mission_mail_valid),.good(frame_good && mission_features[4]),.red(red_stop),
  .near_bar(mission_features[5]),.centered(rows[2] && rows[1] && !(|junction) &&
   centres[26:18]>=120 && centres[26:18]<=200 && centres[17:9]>=120 && centres[17:9]<=200 &&
   int'(centres[17:9])-int'(centres[26:18])>=-30 && int'(centres[17:9])-int'(centres[26:18])<=30),
  .turn_line(rows[1] && (rows[0] || rows[2]) && !(|junction)),
  .turn_position(centres[17:9]),.turn_error(16'(rows[2] ? 2*int'(centres[17:9])-int'(centres[26:18])-160 :
   2*int'(centres[8:0])-int'(centres[17:9])-160)),
  .branches(mission_features[2:0]),.card(mission_features[8:6]),.follow_left,.follow_right,
  .left(game_left),.right(game_right),.inhibit(game_inhibit),.state(game_state),.choice,.visits);
 wire packet_done;
 wire signed [15:0] sent_l,sent_r;
 chassis_json_tx #(.CLKS_PER_BIT(17),.PERIOD_CLKS(40000),.MAX_MMPS(200),.MIN_RUN_PWM(56),
  .LINEAR_FROM_MIN(1),.START_PWM(75),.START_PACKETS(6),.REARM_PACKETS(5),.MAX_PWM(90),.MIN_TURN_PWM(85)) uart(
  .clk,.reset,.inhibit(game_inhibit || hard),.left(game_left),.right(game_right),.tx(),.busy(),
  .packet_done,.packet_zero(),.sent_left_mmps(sent_l),.sent_right_mmps(sent_r));
 logic signed [15:0] sent_pwm_l,sent_pwm_r;
 always_ff @(posedge clk)begin
  if(reset)begin sent_pwm_l<=0;sent_pwm_r<=0;red_seen<=0;end
  else begin
   if(packet_done)begin sent_pwm_l<=16'(uart.drive_left_pwm);sent_pwm_r<=16'(uart.drive_right_pwm);end
   if(red_stop)red_seen<=1;
  end
 end
 assign corner_debug={core.corner_stem,core.near_bar,core.mid_bar,core.far_bar,core.shape_full,core.corner_reacquire,core.corner_centred,core.corner_evidence,core.corner_ambiguous,core.corner_blocked,core.corner_left_old,core.corner_locked,core.corner_active,core.corner_phase};
 assign left=sent_pwm_l;assign right=sent_pwm_r;
 assign state=game_state;assign depth={5'b0,choice};
 assign branches=mission_features[2:0];assign card=mission_features[8:6];
 assign near_bar=mission_features[5];assign good=mission_features[4] && frame_good;
 assign inhibit=game_inhibit || hard;
 assign pending=game.pending_card;assign options=game.options;
endmodule
