// V2 physical DE1-SoC top. AI-assisted integration, shared owner pending.
// GPIO mapping and peripheral configuration are from official 2026 hwtest.
// Existing V1 processing stays in rtl/. No automatic movement after reset.
module robot_board(
 input wire CLOCK_50,
 input wire [3:0] KEY,
 input wire [9:0] SW,
 output wire [9:0] LEDR,
 output wire [6:0] HEX0,HEX1,HEX2,HEX3,HEX4,HEX5,
 inout wire [35:0] GPIO_1,
 input wire IRDA_RXD,
 output wire VGA_CLK,VGA_HS,VGA_VS,VGA_BLANK_N,VGA_SYNC_N,
 output wire [7:0] VGA_R,VGA_G,VGA_B
);
 // Power reset initializes the transport once. KEY0 must not hold the UART in
 // reset while the chassis might still be executing its previous command.
 logic [7:0] power_pipe=8'hff;
 always_ff @(posedge CLOCK_50)power_pipe<={power_pipe[6:0],1'b0};
 wire power_reset=|power_pipe;
 wire clk25,clk10,video_locked,sccb_clk;
 video_pll video_pll_u(.refclk(CLOCK_50),.rst(1'b0),.outclk_0(clk25),.outclk_1(clk10),.locked(video_locked));
 clock_divider #(.DIVISOR(250)) sccb_clk_u(.clk_in(clk25),.clk_out(sccb_clk));
 wire board_reset=power_reset || !KEY[0] || !video_locked;
 wire reset50,reset_sccb;
 reset_sync cr(.clk(CLOCK_50),.arst(board_reset),.reset(reset50));
 reset_sync ir(.clk(sccb_clk),.arst(board_reset),.reset(reset_sccb));

 wire cfg_done,cfg_error,cam_reset_n,cam_pwdn,sioc;
 (* altera_attribute="-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS",preserve *) logic [1:0] wb_sync;
 always_ff @(posedge sccb_clk or posedge reset_sccb)
  if(reset_sccb)wb_sync<=0;else wb_sync<={wb_sync[0],(SW[4] && !SW[9])};
 ov7670_config #(.MOUNT_MVFP(8'h07),.AUTO_WHITE_BALANCE(0)) cfg_u(.clk(sccb_clk),.calibrate(wb_sync[1]),.reset(reset_sccb),.sioc,.siod(GPIO_1[24]),
  .cam_reset_n,.cam_pwdn,.done(cfg_done),.error(cfg_error));
 assign GPIO_1[20]=clk10;assign GPIO_1[11]=cam_reset_n;
 assign GPIO_1[10]=cam_pwdn;assign GPIO_1[25]=sioc;
 (* altera_attribute="-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS",preserve *) logic [1:0] cfg_sync;
 always_ff @(posedge CLOCK_50 or posedge reset50)
  if(reset50)cfg_sync<=0;else cfg_sync<={cfg_sync[0],cfg_done};
 wire stream_arst=board_reset || !cfg_sync[1];
 wire cam_reset,pixel_valid,sof,eof,frame_abort,frame_start;
 wire [7:0] gray;
 wire [15:0] rgb565;
 wire [8:0] x;wire [7:0] y;
 wire cam_clk=GPIO_1[21];
 reset_sync cam_rst(.clk(cam_clk),.arst(stream_arst),.reset(cam_reset));
 wire raw_valid,raw_sof,raw_eof,raw_abort;
 wire [8:0] raw_x;wire [7:0] raw_y,raw_gray;
 camera_to_qvga camera(.pclk(cam_clk),.reset(cam_reset),.href(GPIO_1[22]),.vsync(GPIO_1[23]),
  .data(GPIO_1[19:12]),.pixel_valid(raw_valid),.sof(raw_sof),.eof(raw_eof),.frame_abort(raw_abort),.frame_start,.gray(raw_gray),.rgb565,.x(raw_x),.y(raw_y));

 (* altera_attribute="-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS",preserve *) logic [3:0] key_meta,key_sync;
 (* altera_attribute="-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS",preserve *) logic [9:0] sw_meta,sw_sync;
 logic [3:0] key_previous;
 always_ff @(posedge CLOCK_50)begin
  if(reset50)begin key_meta<=4'hf;key_sync<=4'hf;key_previous<=4'hf;sw_meta<=0;sw_sync<=0;end
  else begin key_meta<=KEY;key_sync<=key_meta;key_previous<=key_sync;sw_meta<=SW;sw_sync<=sw_meta;end
 end
 wire ir_valid,ir_repeat;
 wire [31:0] ir_code;
 nec_decoder remote(.clk(CLOCK_50),.rst(reset50),.ir(IRDA_RXD),.valid(ir_valid),.code(ir_code),.repeat_code(ir_repeat));
 // Numeric 1 STOP; numeric 2 RELEASE (official ir_drive's key-code table).
 // SW9 master enable, SW8 bright-line polarity (0=dark).
 // SW8 selects white tape. SW0 selects plain following.
 wire red_stop,card_driving;
 wire stop_event=red_stop || !sw_sync[9] || !key_sync[1] || (ir_valid && ir_code[23:16]==8'h01);
 wire release_event=sw_sync[9] && ((!key_sync[2]) ||
                                (ir_valid && ir_code[23:16]==8'h02));
 // Polarity is slow configuration, crossed separately and latched by detector SOF.
 (* altera_attribute="-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS",preserve *) logic [1:0] polarity_sync;
 always_ff @(posedge cam_clk or posedge cam_reset)
  if(cam_reset)polarity_sync<=0;else polarity_sync<={polarity_sync[0],sw_sync[8]};

 // SW3:1=000 selects automatic white-line thresholds; other settings are manual; SW8=0 retains dark threshold 96.
 // Set switches while stopped. Configuration is synchronized into the camera
 // domain and the line detector latches the selected threshold at frame start.
 (* altera_attribute="-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS",preserve *) logic [2:0] threshold_meta,threshold_sync;
 always_ff @(posedge cam_clk or posedge cam_reset)
  if(cam_reset)begin threshold_meta<=0;threshold_sync<=0;end
  else begin threshold_meta<=sw_sync[3:1];threshold_sync<=threshold_meta;end
 function automatic [7:0] bright_threshold(input [2:0] setting);
  case(setting)
   0:bright_threshold=0; // automatic per-row thresholds
   1:bright_threshold=160;
   2:bright_threshold=176;
   3:bright_threshold=192;
   4:bright_threshold=224;
   5:bright_threshold=232;
   6:bright_threshold=240;
   7:bright_threshold=248;
  endcase
 endfunction
 wire [7:0] line_threshold=polarity_sync[1] ? bright_threshold(threshold_sync):8'd96;

 // V10: no ultrasonic hardware, samples, or distance-based interlocks.
 assign GPIO_1[27]=1'b0;
 assign GPIO_1[30]=1'b0;assign GPIO_1[35]=1'b0;
 wire [16:0] distance_packet=17'd0; // absent, never a fabricated clear reading
 wire distance_sample=1'b0;

 wire signed [15:0] motor_left,motor_right;
 wire inhibited,hard_inhibited,stopped,cdc_fault,feature_valid,frame_good;
 wire [3:0] nav_state;
 wire [2:0] row_valid,junction;
 wire [26:0] centroids,counts;
 wire [15:0] frame_id;
 wire [8*32-1:0] snap_results;
 wire [53:0] cam_edges;wire [2:0] cam_rows;
 wire teaching=!sw_sync[9] && sw_sync[7];
 (* altera_attribute="-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS",preserve *) logic [1:0] teach_sync,slot_meta,slot_sync;
 always_ff @(posedge cam_clk or posedge cam_reset)begin
  if(cam_reset)begin teach_sync<=0;slot_meta<=0;slot_sync<=0;end
  else begin teach_sync<={teach_sync[0],teaching && !key_sync[2]};slot_meta<=sw_sync[1:0];slot_sync<=slot_meta;end
 end
 wire [3:0] learned;
 wire [7:0] track_gray;
 wire [15:0] marker_rgb;
 marker_stream #(.COMMAND_MAP(1),.PIPELINE_LABEL(1)) stream(.clk(cam_clk),.reset(cam_reset),.valid_in(raw_valid),.sof_in(raw_sof),.eof_in(raw_eof),
  .abort_in(raw_abort),.x_in(raw_x),.y_in(raw_y),.gray_in(raw_gray),.rgb_in(rgb565),
  .teach(teach_sync[1]),.slot(slot_sync),.learned,.edges(cam_edges),.valid_rows(cam_rows),.enable(polarity_sync[1]),
  .pixel_valid,.sof,.eof,.frame_abort,.x,.y,.gray,.track_gray,.marker_rgb);
 robot_core #(.SETTLED_CORNER(1),.CORNER_APPROACH_CYCLES(21000000),.FOLLOW_PROFILE(6),.FRAME_TIMEOUT(2500000),.DISTANCE_TIMEOUT(15000000),.BASE_SPEED(154),.ROBUST_LINE(1),.HOLD_FRAMES(2),.HOLD_CYCLES(5000000),.ROW_FALLBACK(1)) core(
  .card_driving(card_driving),.cam_edges,.cam_rows,.clk(CLOCK_50),.cam_clk,.arst(stream_arst),.pixel_valid,.sof,.eof,.frame_abort,.gray(track_gray),
  .threshold(line_threshold),.dark_line(!polarity_sync[1]),.x,.y,.stop_event,.release_event,
  .bypass(1'b0),.sensor_required(1'b0),.distance_sample,
  .distance_valid(distance_packet[16]),.distance_mm(distance_packet[15:0]),
  .motor_left,.motor_right,.inhibited,.hard_inhibited,.stopped,.cdc_fault,.nav_state,
  .debug_feature_valid(feature_valid),.debug_frame_good(frame_good),.debug_row_valid(row_valid),
  .debug_junction(junction),.debug_centroids(centroids),.debug_counts(counts),.debug_frame_id(frame_id),
  .snap_results);
 // R7 frame grab over JTAG (USB-Blaster): the QVGA grey frame line_detector saw,
 // with its result and adaptive-state words for that same frame. PC-requested
 // only (KEY1 is the stop key): vendor/course_framegrab/tcl/grab_jtag.tcl.
 wire snap_busy,snap_ready;
 frame_snap_qvga #(.N_RESULTS(8)) snap(.pclk(cam_clk),.reset(cam_reset),.frame_start,.px_valid(pixel_valid),
  .grey(track_gray),.x,.y,.results(snap_results),.trigger(1'b0),.busy(snap_busy),.ready(snap_ready));
 wire colour_busy,colour_ready;
 frame_snap_rgb #(.N_RESULTS(8)) colour_snap(.pclk(cam_clk),.reset(cam_reset),.frame_start,
  .px_valid(raw_valid),.rgb(rgb565),.x(raw_x),.y(raw_y),.results(snap_results),
  .trigger(1'b0),.busy(colour_busy),.ready(colour_ready));
 wire video_ready;
 camera_debug_display #(.MARK_EDGES(1)) display(.line_edges(cam_edges),.line_rows(cam_rows),.cam_clk,.video_clk(clk25),.arst(stream_arst),.pixel_valid,.sof,.eof,.frame_abort,
  .gray,.x,.y,.red(VGA_R),.green(VGA_G),.blue(VGA_B),.hsync_n(VGA_HS),.vsync_n(VGA_VS),
  .blank_n(VGA_BLANK_N),.display_valid(video_ready),.scan_x(),.scan_y());
 assign VGA_CLK=clk25;assign VGA_SYNC_N=1'b0;

 // Preserve V1's image-motion branch; pixels only, no metric pose/navigation.
 wire motion_result_valid,match_valid,boundary,motion_dropped,motion_busy;
 wire signed [5:0] dx,dy;
 wire [15:0] reference_id,current_id,dropped_count,best_sad,second_sad;
 wire [7:0] contrast;
 wire motion_accepted,motion_rejected,tracking_valid,continuity_lost,motion_overflow;
 wire signed [31:0] total_x,total_y;
 (* altera_attribute="-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS",preserve *) logic [1:0] measure_sync,measure_clear_sync;

 always_ff @(posedge cam_clk or posedge cam_reset)
  if(cam_reset)begin measure_sync<=0;measure_clear_sync<=0;end
  else begin measure_sync<={measure_sync[0],sw_sync[5] || (sw_sync[8] && !sw_sync[0] && !stopped)};
   measure_clear_sync<={measure_clear_sync[0],!key_sync[3]};end
 wire measure_reset;
 camera_motion #(.R(11)) motion(.clk(cam_clk),.reset(measure_reset),.pixel_valid,.sof,.eof,.frame_abort,.gray,.x,.y,
  .busy(motion_busy),.frame_dropped(motion_dropped),.dropped_frames(dropped_count),
  .result_valid(motion_result_valid),.match_valid,.at_search_boundary(boundary),.dx,.dy,
  .best_sad,.second_sad,.contrast,.reference_id,.current_id);
 motion_measurement #(.DW(6)) motion_status(.clk(cam_clk),.reset(cam_reset),.enable(measure_sync[1]),.clear(measure_clear_sync[1]),.capture_reset(measure_reset),.result_valid(motion_result_valid),.match_valid,
  .at_search_boundary(boundary),.frame_dropped(motion_dropped),.dx,.dy,.reference_id,.current_id,
  .accepted(motion_accepted),.rejected(motion_rejected),.tracking_valid,.continuity_lost,
  .overflow(motion_overflow),.total_x,.total_y);
 wire [31:0] vo_accepted,vo_rejected,vo_absolute_y;
 motion_quality_stats motion_quality(.clk(cam_clk),.reset(measure_reset),.enable(measure_sync[1]),
  .result_valid(motion_result_valid),.match_valid,.at_search_boundary(boundary),.dy,
  .reference_id,.current_id,.accepted_results(vo_accepted),.rejected_results(vo_rejected),.absolute_y_pixels(vo_absolute_y));

 // The core owns ordinary line following. The card task may own the wheels
 // only when explicitly selected on a bright-line course.
 wire mission_cam_valid,mission_cam_good,mission_cam_red,mission_cam_near;
 wire [2:0] mission_cam_branches;
 wire [8:0] mission_features;
 wire [136:0] mission_packet;
 wire [127:0] mission_cam_geometry;
 assign mission_features=mission_packet[8:0];
`ifndef VERILATOR
 wire unused_arm_source;
 snapshot_probes #(.ID("GARM"),.SW(1),.PW(128)) selected_arm_debug(.clk(CLOCK_50),
  .probe(mission_packet[136:9]),.source(unused_arm_source));
`endif
 // KEY2 may be held while the vehicle is repositioned. A synchronized level
 // holds the geometry reset; the toggle also carries a one-cycle IR restart.
 logic geometry_restart_toggle,geometry_restart_previous;
 (* altera_attribute="-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS",preserve *) logic [1:0] geometry_restart_sync,geometry_hold_sync;
 logic geometry_restart_seen;
 always_ff @(posedge CLOCK_50 or posedge reset50)
  if(reset50)begin geometry_restart_toggle<=0;geometry_restart_previous<=0;end
  else begin
   geometry_restart_previous<=release_event;
   if(release_event && !geometry_restart_previous)geometry_restart_toggle<=!geometry_restart_toggle;
  end
 always_ff @(posedge cam_clk or posedge cam_reset)
  if(cam_reset)begin geometry_restart_sync<=0;geometry_hold_sync<=0;geometry_restart_seen<=0;end
  else begin
   geometry_restart_sync<={geometry_restart_sync[0],geometry_restart_toggle};
   geometry_hold_sync<={geometry_hold_sync[0],release_event};geometry_restart_seen<=geometry_restart_sync[1];
  end
 wire geometry_restart=geometry_hold_sync[1] || (geometry_restart_sync[1]!=geometry_restart_seen);
 wire [2:0] camera_card;
 direction_card #(.WIDE_ROI(1)) card_reader(.clk(cam_clk),.reset(cam_reset),.pixel_valid,.sof,.eof,.frame_abort,
  .x,.y,.rgb565(marker_rgb),.card(camera_card));
 wire mission_mail_valid,mission_mail_busy;
 logic mission_overrun;
 (* altera_attribute="-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS",preserve *) logic [1:0] mission_fault_sync;
 mission_vision #(.TILED_STOP(1),.BRANCH_GEOMETRY(1),.STOP_BOTTOM(1)) mission_camera(.clk(cam_clk),.reset(cam_reset),.geometry_reset(geometry_restart),.pixel_valid,.sof,.eof,.frame_abort,
  .gray(track_gray),.rgb565(marker_rgb),.x,.y,.thresholds(line_threshold!=0 ? {3{line_threshold}}:{snap_results[7:0],snap_results[39:32],snap_results[71:64]}),
  .result_valid(mission_cam_valid),.good(mission_cam_good),.red_target(mission_cam_red),.junction_near(mission_cam_near),.branches(mission_cam_branches),.branch_geometry(mission_cam_geometry));
 always_ff @(posedge cam_clk or posedge cam_reset)
  if(cam_reset)mission_overrun<=0;else if(mission_cam_valid && mission_mail_busy)mission_overrun<=1;
 always_ff @(posedge CLOCK_50 or posedge reset50)
  if(reset50)mission_fault_sync<=0;else mission_fault_sync<={mission_fault_sync[0],mission_overrun};
 cdc_mailbox #(.WIDTH(137)) mission_crossing(
  .src_clk(cam_clk),.src_reset(cam_reset),.src_valid(mission_cam_valid),
  .src_data({mission_cam_geometry,camera_card,mission_cam_near,mission_cam_good,mission_cam_red,mission_cam_branches}),.src_busy(mission_mail_busy),
  .dst_clk(CLOCK_50),.dst_reset(reset50),.dst_accept(1'b1),.dst_data(mission_packet),.dst_valid(mission_mail_valid));
 logic [23:0] mission_age;
 always_ff @(posedge CLOCK_50)begin
  if(reset50)mission_age<=24'd15000000;
  else if(mission_mail_valid && mission_features[4])mission_age<=0;
  else if(mission_age<24'd15000000)mission_age<=mission_age+1'b1;
 end
 // A complete red detection uses the same latched stop as the remote.
 assign red_stop=mission_features[4] && mission_features[3];
 wire mission_enabled=!sw_sync[0] && sw_sync[8];
 wire [3:0] card_state;
 assign card_driving=mission_enabled && (card_state==2 || card_state==3 || card_state==4);
 wire mission_fault=cdc_fault || mission_fault_sync[1] || mission_age>=24'd15000000;
 wire signed [15:0] card_left,card_right;
 wire card_inhibit;
 wire [7:0] card_visits;
 wire [2:0] card_choice;
 card_maze #(.GUIDED_BRANCH(1),.PREPLACED(1),.SETTLED_CAPTURE(1),.TURN_MAX_MS(3500),.AXLE_ADVANCE_MS(300),.WAIT_ADVANCE_MS(490)) game(.clk(CLOCK_50),.reset(reset50 || release_event),.enable(mission_enabled),.stopped,.fault(mission_fault),
  .branch_geometry(mission_packet[136:9]),
  .frame_event(mission_mail_valid),.good(frame_good && mission_features[4]),.red(red_stop),
  .near_bar(mission_features[5]),.centered(row_valid[2] && row_valid[1] && !(|junction) &&
   centroids[26:18]>=120 && centroids[26:18]<=200 && centroids[17:9]>=120 && centroids[17:9]<=200 &&
   int'(centroids[17:9])-int'(centroids[26:18])>=-30 && int'(centroids[17:9])-int'(centroids[26:18])<=30),
  .turn_line((row_valid[1] || row_valid[2]) && !(|junction)),
  .turn_position(centroids[17:9]),.turn_error(16'(row_valid[2] ? 2*int'(centroids[17:9])-int'(centroids[26:18])-160 :
   2*int'(centroids[8:0])-int'(centroids[17:9])-160)),
  .branches(mission_features[2:0]),.card(mission_features[8:6]),.follow_left(motor_left),.follow_right(motor_right),
  .left(card_left),.right(card_right),.inhibit(card_inhibit),.state(card_state),.choice(card_choice),.visits(card_visits));
 wire [7:0] mission_depth=mission_enabled ? {1'b1,4'd0,card_choice}:8'd0;
 wire signed [15:0] drive_left=mission_enabled ? card_left:motor_left;
 wire signed [15:0] drive_right=mission_enabled ? card_right:motor_right;
 // A card turn can legitimately lose the white line. Camera integrity and
 // physical stop conditions still override either command source.
 wire transport_inhibit=hard_inhibited || (mission_enabled ? card_inhibit:inhibited) ||
  !sw_sync[9] || board_reset || !cfg_sync[1];
 wire chassis_tx,chassis_busy,packet_done,packet_zero;
 wire signed [15:0] sent_left_mmps,sent_right_mmps;
 wire [23:0] estimated_cm;
 wire distance_saturated;
 command_distance estimate(.clk(CLOCK_50),.reset(reset50),
  .clear(key_previous[3] && !key_sync[3]),.left_mmps(sent_left_mmps),.right_mmps(sent_right_mmps),
  .centimetres_bcd(estimated_cm),.saturated(distance_saturated));
 // Target 120 mm/s gives PWM 38 with the course calibration; tune on the robot.
 chassis_json_tx #(.MAX_MMPS(200),.MIN_RUN_PWM(56),.LINEAR_FROM_MIN(1),.START_PWM(75),.START_PACKETS(6),.REARM_PACKETS(5),.MAX_PWM(90),.MIN_TURN_PWM(85),.PERIOD_CLKS(1000000)) transport(.clk(CLOCK_50),.reset(power_reset),.inhibit(transport_inhibit),
  .left(drive_left),.right(drive_right),.tx(chassis_tx),.busy(chassis_busy),.packet_done,.packet_zero,.sent_left_mmps,.sent_right_mmps);
 assign GPIO_1[31]=chassis_tx;
 // Diagnostic46: observation only, from decoded KEY1/IR stop event to the
 // existing UART completion pulse for a full zero-speed JSON packet.
 wire latency_key=!key_sync[1];
 wire latency_ir=ir_valid && ir_code[23:16]==8'h01;
 wire latency_pending,latency_valid,latency_timeout,latency_armed;
 wire [31:0] latency_last,latency_worst,latency_elapsed;
 wire [7:0] latency_samples;wire [1:0] latency_source;
 stop_latency_meter latency_meter(.clk(CLOCK_50),.reset(reset50),
  .clear(key_previous[3] && !key_sync[3]),
  .running(!stopped && !transport_inhibit && !packet_zero),
  .stop_request(latency_key || latency_ir),.source({latency_ir,latency_key}),
  .packet_done,.packet_zero,.pending(latency_pending),.valid(latency_valid),
  .timed_out(latency_timeout),.armed(latency_armed),.last_cycles(latency_last),
  .worst_cycles(latency_worst),.elapsed_cycles(latency_elapsed),
  .samples(latency_samples),.last_source(latency_source));
 wire [23:0] latency_bcd;
 stop_latency_display latency_display(.clk(CLOCK_50),.reset(reset50),
  .cycles(sw_sync[6] ? latency_worst:latency_last),.bcd(latency_bcd));
 assign GPIO_1[0]=!reset50;assign GPIO_1[5]=1'b1; // Nano released/idle, separate from chassis UART

 // Read-only camera status crossing for LEDs. Motion never crosses into control.
 logic frame_toggle;
 (* altera_attribute="-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS",preserve *) logic [1:0] frame_sync;
 always_ff @(posedge cam_clk or posedge cam_reset)
  if(cam_reset)frame_toggle<=0;else if(eof && pixel_valid)frame_toggle<=!frame_toggle;
 always_ff @(posedge CLOCK_50 or posedge reset50)
  if(reset50)frame_sync<=0;else frame_sync<={frame_sync[0],frame_toggle};
 assign LEDR={sw_sync[9],cdc_fault,(image_mm_saturated || (sw_sync[5] && motion_debug[3])),
              image_mm_negative,!stopped,!transport_inhibit,stopped,frame_good,frame_sync[1],cfg_sync[1]};
 // Atomic diagnostic snapshot keeps the motion datapath observable in hardware.
 // Delay publication so motion_result has updated its accumulated displacement.
 logic motion_publish;
 always_ff @(posedge cam_clk or posedge cam_reset)
  if(cam_reset)motion_publish<=0;else motion_publish<=motion_result_valid || measure_reset;
 wire debug_reset;
 reset_sync debug_rst(.clk(CLOCK_50),.arst(stream_arst),.reset(debug_reset));
 wire [267:0] motion_debug;
 cdc_mailbox #(.WIDTH(268)) motion_debug_crossing(
  .src_clk(cam_clk),.src_reset(cam_reset),.src_valid(motion_publish),
  .src_data({vo_accepted,vo_rejected,vo_absolute_y,total_x,total_y,dx,dy,reference_id,current_id,best_sad,second_sad,contrast,dropped_count,
             1'b0,motion_accepted,motion_rejected,tracking_valid,continuity_lost,motion_overflow,boundary,match_valid}),
  .src_busy(),.dst_clk(CLOCK_50),.dst_reset(debug_reset),.dst_accept(1'b1),.dst_data(motion_debug),.dst_valid());
 wire [31:0] dbg_x=motion_debug[171:140],dbg_y=motion_debug[139:108];
 wire [5:0] dbg_dx=motion_debug[107:102],dbg_dy=motion_debug[101:96];
 wire [23:0] image_mm_bcd;
 wire image_mm_negative,image_mm_saturated;
 image_distance_display image_mm(.clk(CLOCK_50),.reset(debug_reset),
  .image_total_y($signed(dbg_y)),.millimetres_bcd(image_mm_bcd),
  .negative(image_mm_negative),.saturated(image_mm_saturated),.updated());
 logic [7:0] last_ir;
 always_ff @(posedge CLOCK_50)if(reset50)last_ir<=0;else if(ir_valid)last_ir<=ir_code[23:16];
 // Remember why a running car stopped, even if the live state later changes.
 logic [3:0] last_stop_reason,previous_nav;
 always_ff @(posedge CLOCK_50)begin
  if(reset50)begin last_stop_reason<=0;previous_nav<=6;end
  else begin
   previous_nav<=nav_state;
   if((previous_nav==1 || previous_nav==2 || previous_nav==7) &&
      (nav_state==3 || nav_state==4 || nav_state==5 || nav_state==6))last_stop_reason<=nav_state;
  end
 end
 logic [2:0] previous_colour,preview;
 always_ff @(posedge CLOCK_50)begin
  if(reset50)begin previous_colour<=0;preview<=0;end
  else if(mission_mail_valid)begin
   previous_colour<=mission_features[8:6];
   if(!mission_features[4] || mission_features[8:6]!=previous_colour)preview<=0;
   else preview<=mission_features[8:6];
  end
 end
 (* altera_attribute="-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS",preserve *) logic [3:0] learned_meta,learned_sync;
 always_ff @(posedge CLOCK_50)begin learned_meta<=learned;learned_sync<=learned_meta;end
 wire normal_page=sw_sync[7:4]<=1;
 wire [15:0] shown_mm=(|image_mm_bcd[23:16]) ? 16'h9999:image_mm_bcd[15:0];
 wire shown_red=mission_features[4] && mission_features[3];
 wire [2:0] shown_choice=stopped ? preview:card_choice;
 logic [23:0] digits;
 always_comb begin
  case(sw_sync[7:4])
   1:digits=mission_enabled ? {card_visits,8'd0,1'b0,card_choice,(stopped ? 4'd6:card_state)}:dbg_x[23:0];
   2:digits=dbg_y[23:0];
   3:digits={{2{dbg_dx[5]}},dbg_dx,{2{dbg_dy[5]}},dbg_dy,motion_debug[7:0]};
   4:digits={motion_debug[63:48],motion_debug[31:24]};
   5:digits={motion_debug[91:80],motion_debug[75:64]};
   6:digits={motion_debug[47:32],motion_debug[7:0]};
   7:digits=motion_debug[23:0];
   8:digits={dbg_x[31:24],dbg_y[31:24],motion_debug[7:0]};
   // Page 9: configured threshold (2 hex digits), valid-row mask,
   // junction mask, frame-good bit, navigation state. Rows 2/1/0 = near/mid/far.
   9:digits={sw_sync[8] ? bright_threshold(sw_sync[3:1]):8'd96,
             1'b0,row_valid,1'b0,junction,3'b0,frame_good,nav_state};
   // Pages A/B/C: matched pixel count for near/middle/far row, then state.
   10:digits={11'b0,counts[26:18],nav_state};
   11:digits={11'b0,counts[17:9],nav_state};
   12:digits={11'b0,counts[8:0],nav_state};
   // D: six DECIMAL digits, command-estimated path length in centimetres.
   13:digits=estimated_cm;
   // E: card mission state, choice, and visit count.
   14:digits={card_state,mission_depth,card_visits,4'b0};
   // F: d0000 + navigation state; d means ultrasonic disabled.
   15:digits={4'hd,16'd0,nav_state};
   default:digits={12'd0,last_ir,nav_state};
  endcase
  // SW5 measures a fresh window. SW6 keeps the frozen Y result visible after lowering SW5.
  if(!sw_sync[7] && (sw_sync[5] || sw_sync[6]))digits=image_mm_bcd;
  if(normal_page)digits={shown_mm,4'd0,(stopped ? 4'd6:(mission_enabled ?
   ((card_state==1 && inhibited) ? 4'd4:card_state):nav_state))};
  if(teaching)digits={16'd0,2'd0,sw_sync[1:0],learned_sync};
  // Page8 = last, pageC = worst, in MICROSECONDS (003500 = 3.500ms).
  // PageA = C000nn, hexadecimal valid-trial count. KEY3 clears the series.
  if(sw_sync[7:4]==8 || sw_sync[7:4]==12)
   digits=latency_timeout ? 24'hEEEEEE:latency_pending ? 24'hBBBBBB:
          !latency_valid ? 24'hFFFFFF:latency_bcd;
  if(sw_sync[7:4]==10)digits={16'hC000,latency_samples};
 end
 // The course hardware test uses hex_digit to drive one HEX display.
 hex_digit digit0(.d(digits[0+:4]),.blank(1'b0),.seg(HEX0));
 wire [6:0] numeric_hex1;
 // L and r confirm the player's choice on the game page.
 wire [6:0] direction_segments=shown_red ? 7'b0001000:shown_choice==1 ? 7'b1000111:
  shown_choice==4 ? 7'b0101111:7'b1111111;
 assign HEX1=normal_page ? direction_segments:numeric_hex1;
 hex_digit digit1(.d(digits[4+:4]),.blank(1'b0),.seg(numeric_hex1));
 hex_digit digit2(.d(digits[8+:4]),.blank(1'b0),.seg(HEX2));
 hex_digit digit3(.d(digits[12+:4]),.blank(1'b0),.seg(HEX3));
 hex_digit digit4(.d(digits[16+:4]),.blank(1'b0),.seg(HEX4));
 hex_digit digit5(.d(digits[20+:4]),.blank(1'b0),.seg(HEX5));
`ifndef VERILATOR
 // Read physical switches/keys even while KEY0 holds the controller in reset.
 // The reader requires two identical JTAG samples; raw inputs never drive logic.
 // These JTAG sources are unused: diagnostics cannot drive the robot.
 wire unused_board_source,unused_hex_source;
 wire unused_odom_source,unused_osta_source;
 snapshot_probes #(.ID("ODOM"),.SW(1),.PW(172)) odom_debug(.clk(CLOCK_50),
  .probe(motion_debug[171:0]),.source(unused_odom_source));
 snapshot_probes #(.ID("OSTA"),.SW(1),.PW(96)) odom_stats(.clk(CLOCK_50),
  .probe(motion_debug[267:172]),.source(unused_osta_source));
 snapshot_probes #(.ID("BRD0"),.SW(1),.PW(32)) board_io_debug(.clk(CLOCK_50),
  .probe({8'd46,SW,KEY,LEDR}),.source(unused_board_source));
 wire unused_latency_source;
 snapshot_probes #(.ID("LAT0"),.SW(1),.PW(128)) latency_debug(.clk(CLOCK_50),
  .probe({latency_last,latency_worst,latency_elapsed,latency_samples,
          4'd0,latency_armed,latency_timeout,latency_pending,latency_valid,6'd0,latency_source,8'd0}),
  .source(unused_latency_source));
 snapshot_probes #(.ID("HEXS"),.SW(1),.PW(42)) hex_io_debug(.clk(CLOCK_50),
  .probe({HEX5,HEX4,HEX3,HEX2,HEX1,HEX0}),.source(unused_hex_source));
`endif
endmodule





