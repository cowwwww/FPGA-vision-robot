// Algorithm loop at 2 MHz. Pixel pins and UART timing use the full board test.
module fast_top(
 input logic clk,reset,pixel_valid,sof,eof,release_event,range_sample,
 input logic [8:0] x,
 input logic [7:0] y,gray,
 input logic [15:0] rgb565,range_mm,
 output wire signed [15:0] left,right,
 output wire inhibit,
 output wire [3:0] state,nav_state,
 output wire [7:0] depth,visits,
 output wire returning,
 output wire [2:0] rows,branches,
 output wire [26:0] centres
);
 wire [2:0] card;
 wire red,good,hard,game_inhibit;
 wire [3:0] game_state;
 wire signed [15:0] game_left,game_right;
 wire signed [15:0] follow_left,follow_right;
 wire core_inhibit,stopped,fault,feature_valid,frame_good;
 wire [255:0] snap;
 wire [53:0] cam_edges;wire [2:0] cam_rows;
 wire [15:0] marker_rgb;
 wire [7:0] track_gray,py;
 wire [8:0] px;
 wire pv,ps,pe,pa;
 marker_stream stream(.clk,.reset,.valid_in(pixel_valid),.sof_in(sof),.eof_in(eof),.abort_in(1'b0),
  .x_in(x),.y_in(y),.gray_in(gray),.rgb_in(rgb565),.teach(1'b0),.slot(2'd0),.learned(),
  .edges(cam_edges),.valid_rows(cam_rows),.enable(1'b1),.pixel_valid(pv),.sof(ps),.eof(pe),.frame_abort(pa),
  .x(px),.y(py),.gray(),.track_gray,.marker_rgb);
 robot_core #(.FRAME_TIMEOUT(100000),.DISTANCE_TIMEOUT(600000),.CORNER_APPROACH_CYCLES(1040000),.CORNER_MIN_CYCLES(700000),.CORNER_PIVOT_MAX_CYCLES(3800000),.CORNER_TIMEOUT_CYCLES(8000000),.FOLLOW_PROFILE(6),.BASE_SPEED(154),
  .ROBUST_LINE(1),.HOLD_FRAMES(2),.HOLD_CYCLES(200000),.ROW_FALLBACK(1)) core(
  .card_driving(game_state>=2),.hard_inhibited(hard),
  .cam_edges,.cam_rows,.clk,.cam_clk(clk),.arst(reset),.pixel_valid(pv),.sof(ps),.eof(pe),.frame_abort(pa),.gray(track_gray),
  .threshold(8'd0),.dark_line(1'b0),.x(px),.y(py),.stop_event(red && good),.release_event,
  .bypass(1'b0),.sensor_required(1'b0),.distance_sample(range_sample),
  .distance_valid(1'b1),.distance_mm(range_mm),.motor_left(follow_left),.motor_right(follow_right),
  .inhibited(core_inhibit),.stopped,.cdc_fault(fault),.nav_state,
  .debug_feature_valid(feature_valid),.debug_frame_good(frame_good),.debug_row_valid(rows),
  .debug_junction(),.debug_centroids(centres),.debug_counts(),.debug_frame_id(),.snap_results(snap));
 wire result_valid,near_line;
 mission_vision vision(.clk,.reset,.pixel_valid(pv),.sof(ps),.eof(pe),.frame_abort(pa),.gray(track_gray),.rgb565(marker_rgb),.x(px),.y(py),
  .thresholds({snap[7:0],snap[39:32],snap[71:64]}),.result_valid,.good,.red_target(red),.junction_near(near_line),.branches);
 wire [2:0] choice;
 direction_card #(.WIDE_ROI(1)) colors(.clk,.reset,.pixel_valid(pv),.sof(ps),.eof(pe),.frame_abort(pa),.x(px),.y(py),.rgb565(marker_rgb),.card);
 card_maze #(.PREPLACED(1),.AXLE_ADVANCE_MS(490),.CLKS_PER_MS(2000)) game(.clk,.reset,.enable(1'b1),.stopped,.fault(fault || (hard && game_state!=0 && !stopped)),
  .frame_event(feature_valid),.good(frame_good && good),.red(red),.near_bar(near_line),
  .centered(rows[2] && centres[26:18]>=140 && centres[26:18]<=180),.branches,.card,
  .follow_left,.follow_right,.left(game_left),.right(game_right),.inhibit(game_inhibit),.state(game_state),.choice,.visits);
 logic red_seen;
 always_ff @(posedge clk)begin
  if(reset)red_seen<=0;else if(red && good)red_seen<=1;
 end
 assign state=(red_seen && stopped) ? 6:game_state;
 assign inhibit=0;
 chassis_json_tx #(.CLKS_PER_BIT(17),.PERIOD_CLKS(40000),.MAX_MMPS(200),.MIN_RUN_PWM(56),.LINEAR_FROM_MIN(1),.START_PWM(75),.START_PACKETS(6),.REARM_PACKETS(5),.MAX_PWM(90),.MIN_TURN_PWM(85)) uart(.clk,.reset,.inhibit(game_inhibit || hard),.left(game_left),.right(game_right),.tx(),.busy(),.packet_done(),.packet_zero(),.sent_left_mmps(left),.sent_right_mmps(right));
 assign depth={5'b0,choice},returning=0;
endmodule
