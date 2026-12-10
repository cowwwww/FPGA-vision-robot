`timescale 1ns/1ps
/* verilator lint_off BLKSEQ */
/* verilator lint_off PROCASSINIT */
/* verilator lint_off UNUSEDSIGNAL */
/* verilator lint_off UNDRIVEN */
/* verilator lint_off REALCVT */
/* verilator lint_off WIDTHTRUNC */
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off IMPLICITSTATIC */
/* verilator lint_off MULTIDRIVEN */
/* verilator lint_off PINCONNECTEMPTY */
/* verilator lint_off SYNCASYNCNET */
/* verilator lint_off ZERODLY */
/*
 *  world_tb -- a design (top_level) on a simulated robot, in a world read from a file.
 *
 *      the world file --> robot_world --picture--> camera model --GPIO_1[10..25]--> top_level --GPIO_1[31]--> chassis model
 *                              ^   ^                                                   ^   |                           |
 *                              |   +--- moves the balls and walkers, reports touches   |   +-- GPIO_1[27] --> ultrasonic model
 *                              +---------------------------- where the robot is -------+-------------------------------+
 *
 *  The models are connected to the top level's pins by name (top_level dut (.*)), as on
 *  the Robot Adaptor Board: the camera on GPIO_1[10..25], the chassis on GPIO_1[31] (and 33), ultrasonic sensor 1
 *  on GPIO_1[27] (TRIG) and GPIO_1[29] (ECHO), and up to two more ultrasonic sensors when the world file's sonar
 *  lines give them, each on its header's pins (J4 on the 2026 board: TRIG GPIO_1[35], ECHO GPIO_1[34]; the 2025
 *  board's spare header: GPIO_1[30] and GPIO_1[32]; without a sensor there, those pins are left to the design). What is in the world comes from a world file (+world=), so
 *  changing the world needs no SystemVerilog; what the robot must do comes from mission.svh, included below
 *  (simulate.sh points the include path at its folder). Every DE1-SoC pin name below is a signal here: a top
 *  level with a port the bench lacks needs a signal of that name and width added here.
 *
 *  Every millisecond the world moves its balls and walkers and checks the robot's outline against them
 *  (world.step()); at the start of every camera frame it draws the picture from where the robot is.
 *
 *  Writes, into the folder +out= names (the workspace's, or an example's): path.csv (every 10 ms: the pose, the wheel speeds,
 *  the commands, the target's bearing, range and gap, the ultrasonic distance, LEDR), objects.csv (every 10 ms:
 *  where each moving thing is), and every FRAMES_EVERY-th camera frame as the design receives it (every fourth
 *  pixel of every fourth row: 160 x 120) into frames/, for tools/plot_world.py.
 *
 *  A `define PROBE in mission.svh (`define PROBE dut.state) adds a column, probe, of that signal to path.csv.
 *
 *  The world file's expect lines are checked here too (as well as mission.svh's own checks), and a run with them ends
 *  early once every goal is met and the robot has stood still for half a second (unless an expect line says
 *  run_to_end=1). For expect map_within_m, the design reports where it found something on GPIO_1[5] (the Arduino
 *  Nano's RX pin, which this bench does not model), as a UART at 115200 baud, 8N1, in either of two forms: a line of
 *  text, F, x and y in millimetres in the world's frame, then a newline ("F 1300 -450\n"; anything after y, such as a
 *  colour's name, is ignored, and other lines are ignored too), or five bytes, 0xA5, then x and y, each a signed
 *  16-bit number, low byte first. (On the robot those bytes go to the Nano, which could pass them on.)
 *
 *  Plusargs: +world=FILE (the world; required) +seed=N (draw the world file's ranges; 0 = their middles)
 *            +target=NAME (the thing path.csv measures, if the mission does not say)
 *            +out=DIR/ (where the outputs go) +max_s= (the time limit; default the mission's) +frames_every=
 *            (default 4; a large number saves none) +x0= +y0= +heading0= (the start, instead of the world file's
 *            robot line) +sw= (the switches; default 1: SW0 up) +clock50=0 (CLOCK_50 held still, for a design that
 *            does not use it) +key0_us= (how long KEY0 is held at power-up; default 20000)
 */
module world_tb;
    localparam int  SCW = 328, SCH = 244;            // the world's picture: half the camera's sensor each way
    localparam real PI = 3.14159265358979, DEG = PI / 180.0;
    localparam int  CAM_W = 640, CAM_H = 480;        // the picture the course's camera code configures

    // ---- the DE1-SoC's pins: the top level's ports are connected by name -----------------------------------
    logic        CLOCK_50 = 1'b0;
    wire         CLOCK2_50 = CLOCK_50, CLOCK3_50 = CLOCK_50, CLOCK4_50 = CLOCK_50;
    logic [3:0]  KEY = 4'b1110;                      // KEY0 held down at power-up: reset
    logic [9:0]  SW  = 10'b0000000001;               // SW0 up
    wire  [9:0]  LEDR;
    wire  [6:0]  HEX0, HEX1, HEX2, HEX3, HEX4, HEX5;
    wire  [35:0] GPIO_0, GPIO_1;
    wire         VGA_CLK, VGA_HS, VGA_VS, VGA_BLANK_N, VGA_SYNC_N;   // the rest of the DE1-SoC's pins, for a top level that has them
    wire  [7:0]  VGA_R, VGA_G, VGA_B;
    wire         IRDA_RXD = 1'b1, IRDA_TXD;          // the IR receiver's output idles high
    wire         AUD_ADCDAT = 1'b0, AUD_ADCLRCK, AUD_BCLK, AUD_DACDAT, AUD_DACLRCK, AUD_XCK;
    wire         FPGA_I2C_SCLK, FPGA_I2C_SDAT;
    wire         ADC_CS_N, ADC_DIN, ADC_DOUT = 1'b0, ADC_SCLK;
    wire         PS2_CLK, PS2_DAT, PS2_CLK2, PS2_DAT2;
    wire         FAN_CTRL;
    pullup(FPGA_I2C_SDAT);
`ifdef DUT_STEER_SIGN                                    // the negative test: the design's steering reversed (STEER_SIGN)
    localparam int STEER_SIGN = `DUT_STEER_SIGN;
    top_level #(.STEER_SIGN(STEER_SIGN)) dut (.*);
`else
    localparam int STEER_SIGN = 1;
    top_level dut (.*);
`endif
    initial if (!$test$plusargs("clock50=0")) forever #10 CLOCK_50 = ~CLOCK_50;

    // ---- the camera on J2 ------------------------------------------------------------------------------------
    wire pclk, vsync, href; wire [7:0] d;
    assign GPIO_1[21] = pclk; assign GPIO_1[22] = href; assign GPIO_1[23] = vsync; assign GPIO_1[19:12] = d;
    pullup(GPIO_1[24]);                              // SIO_D: the SCCB data line is open-drain
    int cam_frames, cam_writes, cam_errors;
    ov7670_model #(.VERBOSE(1), .SCENE_FILE("tb/world_seed.hex"), .SCENE_W(SCW), .SCENE_H(SCH)) cam (
        .sio_c(GPIO_1[25]), .sio_d(GPIO_1[24]), .xclk(GPIO_1[20]), .reset_n(GPIO_1[11]), .pwdn(GPIO_1[10]),
        .pclk(pclk), .vsync(vsync), .href(href), .d(d),
        .scene_mode(0), .scene_x0(0), .scene_y0(0), .scene_code(8'h00),
        .frames_done(cam_frames), .write_count(cam_writes), .error_count(cam_errors));

    // ---- the chassis on J5 -------------------------------------------------------------------------------------
    real x, y, h, vl, vr, cl, cr; int n_cmd, n_prob; wire chassis_tx;
    ugv02_model chassis (.rx(GPIO_1[31]), .tx(chassis_tx), .x_m(x), .y_m(y), .heading_rad(h), .v_left(vl), .v_right(vr),
                         .cmd_left(cl), .cmd_right(cr), .commands(n_cmd), .problems(n_prob));
    assign GPIO_1[33] = chassis_tx;
    assign GPIO_1[3] = 1'b1;                         // the Arduino Nano's TX idles high: the Nano is not modelled

    // Our transmitter sends one newline at power-up to discard an old partial packet.
    // Allow only that first empty line, before any command has been sent.
    int startup_separator=0;
    initial begin
        #100us;
        if(chassis.lines==1 && chassis.last_line=="" && chassis.problems==1 &&
           chassis.commands==0 && chassis.n_malformed==1) startup_separator=1;
    end

    // ---- the world: the picture at the start of every frame; the things that move, every millisecond -----------
    robot_world #(.SCENE_W(SCW), .SCENE_H(SCH)) world ();
    bit replaying = 0;                               // +replay=: a grabbed frame instead of the world's picture
    always @(posedge vsync) begin
        chassis.update();
        if (!replaying) begin
            world.render(chassis.x_m, chassis.y_m, chassis.heading_rad);
            for (int i = 0; i < SCW * SCH; i++) cam.video.scene_mem[i] = world.scene[i];
        end
    end
    // A frame grabbed on the robot (MP Resources 1.3: grab.py's scene.hex, 656 x 488 words, one per sensor pixel), shown
    // by the camera model in every frame instead of the world: what does the design make of a real picture? The camera
    // model here takes the sensor at half resolution, so every second pixel of every second row (the grab's stored pixels).
    task automatic load_replay(input string file);
        int fd;
        logic [23:0] word;
        fd = $fopen(file, "r");
        if (fd == 0) fail_now($sformatf("cannot open the grabbed scene %s (a frame grab's scene.hex)", file));
        for (int yy = 0; yy < 2 * SCH; yy++)
            for (int xx = 0; xx < 2 * SCW; xx++) begin
                if ($fscanf(fd, "%h", word) != 1) fail_now($sformatf("%s ends early: a scene.hex has 656 x 488 words", file));
                if (yy % 2 == 0 && xx % 2 == 0) cam.video.scene_mem[(yy / 2) * SCW + xx / 2] = word;
            end
        $fclose(fd);
        replaying = 1;
        $display("[tb] REPLAY: the camera shows %s in every frame, not the world (the robot still moves, but its picture does not)", file);
    endtask

    // ---- the ultrasonic sensors: sensor 1 on J3 (TRIG GPIO_1[27], ECHO GPIO_1[29]) unless the world file moves it, and up
    //      to two more from the world file's sonar lines, each on its own header's pins ------------------------------------
    int sonar_mm = -1, s_meas, s_err, s_notes, s_last;
    int sonar2_mm = -1, sonar3_mm = -1, s2_meas, s2_err, s2_notes, s2_last, s3_meas, s3_err, s3_notes, s3_last;
    int n_sonar = 1, t1 = 27, e1 = 29, t2 = 30, e2 = 0, t3 = 30, e3 = 0;
    wire trig1 = GPIO_1[t1], trig2 = (n_sonar >= 2) && GPIO_1[t2], trig3 = (n_sonar >= 3) && GPIO_1[t3];
    wire echo1, echo2, echo3;
    hcsr04_model #(.NAME("SONAR-1"), .VERBOSE(0)) sonar1 (.trig(trig1), .echo(echo1), .distance_mm(sonar_mm),
        .object_present(sonar_mm >= 0), .measurements(s_meas), .errors(s_err), .notes(s_notes), .last_echo_us(s_last));
    hcsr04_model #(.NAME("SONAR-2"), .VERBOSE(0)) sonar2 (.trig(trig2), .echo(echo2), .distance_mm(sonar2_mm),
        .object_present(sonar2_mm >= 0), .measurements(s2_meas), .errors(s2_err), .notes(s2_notes), .last_echo_us(s2_last));
    hcsr04_model #(.NAME("SONAR-3"), .VERBOSE(0)) sonar3 (.trig(trig3), .echo(echo3), .distance_mm(sonar3_mm),
        .object_present(sonar3_mm >= 0), .measurements(s3_meas), .errors(s3_err), .notes(s3_notes), .last_echo_us(s3_last));
    // each ECHO pin a sensor uses is driven by that sensor; one no sensor uses is the design's
    assign GPIO_1[29] = (e1 == 29) ? echo1 : (n_sonar >= 2 && e2 == 29) ? echo2 : (n_sonar >= 3 && e3 == 29) ? echo3 : 1'bz;
    assign GPIO_1[34] = (e1 == 34) ? echo1 : (n_sonar >= 2 && e2 == 34) ? echo2 : (n_sonar >= 3 && e3 == 34) ? echo3 : 1'bz;
    assign GPIO_1[32] = (e1 == 32) ? echo1 : (n_sonar >= 2 && e2 == 32) ? echo2 : (n_sonar >= 3 && e3 == 32) ? echo3 : 1'bz;
    bit world_ready = 0;
    always #1ms if (world_ready) begin
        chassis.update();                            // first: the chassis model's own 1 ms update may come after this block
        world.step(chassis.x_m, chassis.y_m, chassis.heading_rad);
        sonar_mm = world.range_ahead_mm(chassis.x_m, chassis.y_m, chassis.heading_rad);
        if (n_sonar >= 2) sonar2_mm = world.reading_mm(2, chassis.x_m, chassis.y_m, chassis.heading_rad);   // with its noise, if any
        if (n_sonar >= 3) sonar3_mm = world.reading_mm(3, chassis.x_m, chassis.y_m, chassis.heading_rad);
    end

    // ---- the picture the design receives, for mission.gif: the bench's own ov7670_capture on the camera's pins ------
    // It starts saving once the camera has had no SCCB write for two whole frames (the configuration is over).
    wire        m_frame_start, m_valid;
    wire [15:0] m_px;
    wire [9:0]  m_x;
    wire [8:0]  m_y;
    ov7670_capture monitor (.pclk(pclk), .vsync(vsync), .href(href), .d(d),
                            .frame_start(m_frame_start), .valid(m_valid), .pixel(m_px), .x(m_x), .y(m_y));
    string out = "", world_file = "";
    int frames_every = 4, saved = 0, frame_no = 0, fd_frames = 0, quiet_frames = 0, writes_seen = 0;
    logic [15:0] view [0:119][0:159];
    always @(posedge pclk) begin
        if (m_valid && m_x[1:0] == 2'b00 && m_y[1:0] == 2'b00 && m_x < 10'd640 && m_y < 9'd480) view[m_y >> 2][m_x >> 2] = m_px;
        if (m_frame_start) begin
            if (cam_writes == writes_seen && cam_writes > 0) quiet_frames++;
            else begin quiet_frames = 0; writes_seen = cam_writes; end
            if (quiet_frames >= 2) begin
                frame_no++;
                if (frame_no % frames_every == 0) save_view();
            end
        end
    end
    task automatic save_view();
        int fd; string f;
        if (fd_frames == 0) return;
        f = $sformatf("%sframes/cam_%04d.ppm", out, frame_no);
        fd = $fopen(f, "wb");
        if (fd == 0) begin
            if (saved == 0) $display("[tb] cannot write %s (no frames/ folder?): no camera frames will be saved", f);
            saved = -1000000;
            return;
        end
        $fwrite(fd, "P6\n160 120\n255\n");
        for (int r = 0; r < 120; r++) for (int c = 0; c < 160; c++)
            $fwrite(fd, "%c%c%c", {view[r][c][15:11], view[r][c][15:13]}, {view[r][c][10:5], view[r][c][10:9]}, {view[r][c][4:0], view[r][c][4:2]});
        $fclose(fd);
        $fwrite(fd_frames, "%0.4f,%s\n", $realtime / 1.0e9, f);
        saved++;
    endtask

    // ---- checks ------------------------------------------------------------------------------------------------------
    int fails = 0, checks = 0;
    task automatic check(input bit ok, input string what);
        checks++;
        if (ok) $display("  ok: %s", what);
        else begin fails++; $display("FAIL: %s", what); end
    endtask
    function automatic real absr(input real v); return (v < 0.0) ? -v : v; endfunction
    function automatic string sel(input bit c, input string a, input string b); return c ? a : b; endfunction
    function automatic real t_now(); return $realtime / 1.0e9; endfunction
    task automatic fail_now(input string why);           // stop here: the run cannot go on
        $display("FAILED: %s", why);
        $finish;
        #1ns;                                            // (the simulation ends before this delay does)
    endtask

    // ---- reports from the design, for expect map_within_m, on GPIO_1[5]: a line "F <x_mm> <y_mm>", or 0xA5, x_mm, y_mm
    // (16-bit, low byte first) -----------------------------------------------------------------------------------------
    localparam real REPORT_BIT_NS = 1.0e9 / 115200.0;
    logic [7:0] rep_b [0:4];
    int rep_n = 0, reports = 0;
    string rep_line = "";
    initial forever begin : report_rx
        logic [7:0] b;
        int xmm, ymm;
        @(negedge GPIO_1[5]);
        #(REPORT_BIT_NS * 1.5);                          // the middle of bit 0
        for (int i = 0; i < 8; i++) begin b[i] = GPIO_1[5]; #(REPORT_BIT_NS); end
        if (rep_n == 0 && b != 8'hA5) begin              // not a five-byte report: a line of text, F x_mm y_mm
            if (b == 8'h0A) begin
                if (rep_line.len() > 2 && rep_line.getc(0) == 8'h46 &&
                    $sscanf(rep_line.substr(1, rep_line.len() - 1), "%d %d", xmm, ymm) == 2) begin
                    world.expect_report(real'(xmm) / 1000.0, real'(ymm) / 1000.0);
                    reports++;
                end
                rep_line = "";
            end else if (b != 8'h0D && rep_line.len() < 80) rep_line = $sformatf("%s%c", rep_line, b);
            continue;
        end
        rep_b[rep_n] = b; rep_n++;
        if (rep_n == 5) begin
            world.expect_report(real'($signed({rep_b[2], rep_b[1]})) / 1000.0, real'($signed({rep_b[4], rep_b[3]})) / 1000.0);
            reports++; rep_n = 0;
        end
    end

    // ---- every line the design sends the chassis (GPIO_1[31]), with its first byte's time: for the reaction times ----
    string cmd_text = "";
    real   cmd_t0 = 0.0;
    initial forever begin : command_rx
        logic [7:0] b;
        @(negedge GPIO_1[31]);
        if (cmd_text == "") cmd_t0 = $realtime / 1.0e9;
        #(REPORT_BIT_NS * 1.5);
        for (int i = 0; i < 8; i++) begin b[i] = GPIO_1[31]; #(REPORT_BIT_NS); end
        if (b == 8'h0A) begin world.command_line(cmd_text, cmd_t0); cmd_text = ""; end
        else if (b != 8'h0D && cmd_text.len() < 200) cmd_text = $sformatf("%s%c", cmd_text, b);
    end

    // ---- the mission: what the robot must do (mission.svh, the workspace's or an example's) ---------------------------
    // It sets `target` (an object of the world, for path.csv) and `summary` (for the PASS line), and defines
    // MISSION_MAX_S, mission_start(), mission_tick() (every 10 ms), mission_done() and mission_end() (the checks).
    int    target = -1;
    string summary = "";
    `include "mission.svh"

    // ---- a probe: mission.svh's `define PROBE (a signal inside the design), written to path.csv ------------------------
`ifdef PROBE
    wire [31:0] probe = 32'(`PROBE);
`endif

    // ---- the path and the moving things, every 10 ms ----------------------------------------------------------------
    int fd_path = 0, fd_obj = 0;
    string sonar_head = "";
    bit    sonar_cols = 0;
    always #10ms if (fd_path != 0) begin
        chassis.update();
        $fwrite(fd_path, "%0.3f,%0.5f,%0.5f,%0.3f,%0.4f,%0.4f,%0.3f,%0.3f,%0.3f,%0.4f,%0.4f,%0d,%0d",
                t_now(), chassis.x_m, chassis.y_m, chassis.heading_rad / DEG, chassis.v_left, chassis.v_right, chassis.cmd_left, chassis.cmd_right,
                (target >= 0) ? world.bearing_deg(target, chassis.x_m, chassis.y_m, chassis.heading_rad) : 0.0,
                (target >= 0) ? world.range_m(target, chassis.x_m, chassis.y_m, chassis.heading_rad) : 0.0,
                (target >= 0) ? world.sonar_gap_m(target, chassis.x_m, chassis.y_m, chassis.heading_rad) : 0.0, sonar_mm, LEDR);
        if (sonar_cols) begin                        // each sensor: what the world puts in its beam (mm), and the echo it sent (us)
            $fwrite(fd_path, ",%0d,%0d", sonar_mm, s_last);
            if (n_sonar >= 2) $fwrite(fd_path, ",%0d,%0d", sonar2_mm, s2_last);
            if (n_sonar >= 3) $fwrite(fd_path, ",%0d,%0d", sonar3_mm, s3_last);
        end
`ifdef PROBE
        $fwrite(fd_path, ",%0d", probe);
`endif
        $fwrite(fd_path, "\n");
        for (int k = 0; k < world.ox.size(); k++) if (world.is_ball(k) || world.is_walker(k))
            $fwrite(fd_obj, "%0.3f,%0d,%s,%0.4f,%0.4f,%0.4f\n", t_now(), k, world.oname[k], world.ox[k], world.oy[k], world.oz[k]);
    end

    real x0 = 0.0, y0 = 0.0, hdg0 = 0.0, max_s = -1.0, key0_us = 20000.0;
    string replay_file = "", target_name = "";
    int  sw = 1, cam_problems = -1, loops = 0, mistakes = 0;
    initial begin
        $timeformat(-3, 3, " ms", 10);
        if (!$value$plusargs("world=%s", world_file)) fail_now("no world file: run with +world=<file> (./simulate.sh does)");
        if ($value$plusargs("out=%s", out)) ;
        if ($value$plusargs("frames_every=%d", frames_every)) ;
        if ($value$plusargs("sw=%d", sw)) SW = 10'(sw);
        if ($value$plusargs("key0_us=%f", key0_us)) ;
        max_s = MISSION_MAX_S;
        if ($value$plusargs("replay=%s", replay_file)) max_s = 1.0;   // a second of a grabbed frame is plenty
        if ($value$plusargs("max_s=%f", max_s)) ;

        // ---- the world, from its file ------------------------------------------------------------------------------
        world.load(world_file, mistakes);
        if (mistakes > 0) fail_now($sformatf("the world file %s has mistakes (above)", world_file));
        if (world.expect_max_s > 0.0 && !$test$plusargs("max_s=") && replay_file == "") max_s = world.expect_max_s;   // expect max_s=
        world.describe();
        if (world.robot_given) begin x0 = world.robot_x; y0 = world.robot_y; hdg0 = world.robot_heading_deg; end
        if ($value$plusargs("x0=%f", x0)) ;
        if ($value$plusargs("y0=%f", y0)) ;
        if ($value$plusargs("heading0=%f", hdg0)) ;
        chassis.set_pose(x0, y0, hdg0);
        n_sonar = world.n_sonars; t1 = world.sp_trig[1]; e1 = world.sp_echo[1];
        if (n_sonar >= 2) begin t2 = world.sp_trig[2]; e2 = world.sp_echo[2]; end
        if (n_sonar >= 3) begin t3 = world.sp_trig[3]; e3 = world.sp_echo[3]; end
        sonar_cols = n_sonar > 1 || world.sp_moved;
        if (world.robot_v_step >= 0.0 || world.robot_deadband >= 0 || world.robot_track > 0.0 || world.robot_tau >= 0.0 || world.robot_latency >= 0.0)
            chassis.set_robot(world.robot_v_step, world.robot_deadband, world.robot_track, world.robot_tau, world.robot_latency);
        world.step(x0, y0, hdg0 * DEG);              // the world's clock starts, with the robot here
        world_ready = 1;
        $display("SAMPLED: seed %0d:%s", world.seed, sel(world.seed == 0, " (none: without a seed the world is as its plain values say)",
                                                         sel(world.sampled == "", " (the world file has no vary lines)", world.sampled)));
        mission_start();
        if (target < 0 && $value$plusargs("target=%s", target_name)) begin
            target = world.find(target_name);
            if (target < 0) $display("[tb] +target=%s: nothing in the world is called that (path.csv's target columns stay 0)", target_name);
        end
        if (replay_file != "") load_replay(replay_file);
        fd_path = $fopen({out, "path.csv"}, "w");
        sonar_head = "";
        for (int k = 1; k <= n_sonar; k++) sonar_head = {sonar_head, $sformatf(",sonar_%s_mm,sonar_%s_echo_us", world.sp_name[k], world.sp_name[k])};
        sonar_head = {"t_s,x_m,y_m,heading_deg,v_left,v_right,cmd_left,cmd_right,target_bearing_deg,target_range_m,target_gap_m,sonar_mm,ledr",
                      sonar_cols ? sonar_head : ""};
`ifdef PROBE
        sonar_head = {sonar_head, ",probe"};
`endif
        $fwrite(fd_path, "%s\n", sonar_head);
        fd_obj = $fopen({out, "objects.csv"}, "w");
        $fwrite(fd_obj, "t_s,k,name,x_m,y_m,z_m\n");
        if (frames_every < 1000000) begin
            fd_frames = $fopen({out, "frames/frames.csv"}, "w");
            if (fd_frames != 0) $fwrite(fd_frames, "t_s,file\n");
            else $display("[tb] cannot write %sframes/frames.csv: no camera frames will be saved", out);
        end
        $display("[tb] start at (%0.2f, %0.2f) heading %0.1f deg; SW = %b; KEY0 held for %0.0f us; running for up to %0.1f s%s",
                 x0, y0, hdg0, SW, key0_us, max_s, sel(STEER_SIGN < 0, "; STEERING SIGN REVERSED (negative test)", ""));

        // power-up: KEY0 held, then released (a reset shorter than the slowest clock's period, the camera's 100 kHz
        // SCCB clock, can be missed by a design that does not start in reset)
        #(key0_us * 1us) KEY[0] = 1'b1;

        // run until the mission is over or the time limit, saying where the robot is every half second
        while (t_now() < max_s - 1.0e-9) begin
            #10ms;
            chassis.update();
            if (cam_problems < 0 && quiet_frames >= 2) begin       // the configuration is over: check it once
                $display("[tb @%0.3f s] the camera has had no SCCB write for two frames (%0d writes): its configuration", t_now(), cam_writes);
                cam_problems = cam.check_course_config(1, CAM_W, CAM_H);
            end
            mission_tick();
            world.expect_tick(chassis.x_m, chassis.y_m, chassis.heading_rad, chassis.v_left, chassis.v_right);
            if (++loops % 50 == 0)
                $display("[tb @%0.2f s] robot (%0.3f, %0.3f) heading %0.1f deg, wheels L %0.3f R %0.3f m/s%s; ultrasonic %s; LEDR %b",
                         t_now(), chassis.x_m, chassis.y_m, chassis.heading_rad / DEG, chassis.v_left, chassis.v_right,
                         sel(target >= 0, $sformatf("; \"%s\" %0.1f deg off, %0.3f m from the lens", (target >= 0) ? world.oname[target] : "",
                                                    (target >= 0) ? world.bearing_deg(target, chassis.x_m, chassis.y_m, chassis.heading_rad) : 0.0,
                                                    (target >= 0) ? world.range_m(target, chassis.x_m, chassis.y_m, chassis.heading_rad) : 0.0), ""),
                         sel(sonar_mm < 0, "nothing in range", $sformatf("%0d mm", sonar_mm)), LEDR);
            if (!replaying && (mission_done() || (world.ex_kind.size() > 0 && !world.expect_to_end && world.expect_done(chassis.x_m, chassis.y_m, chassis.heading_rad)))) break;
        end
        chassis.update();
        $fclose(fd_path); fd_path = 0; $fclose(fd_obj);
        if (fd_frames != 0) begin $fclose(fd_frames); fd_frames = 0; end

        $display("[tb] the end, at %0.2f s: %0d camera frames, %0d saved for the GIF; the robot drove %0.3f m and turned %0.1f deg; final pose (%0.3f, %0.3f) m, heading %0.1f deg",
                 t_now(), cam_frames, (saved < 0) ? 0 : saved, chassis.odometer_m, chassis.turned_rad / DEG, chassis.x_m, chassis.y_m, chassis.heading_rad / DEG);
        chassis.print_summary();
        world.print_events();

        // ---- the bench's own checks: the camera set up as the course's code does, every line taken by the chassis ---------
        if (cam_writes == 0)
            check(0, "the design never wrote to the camera (SIO_C GPIO_1[25], SIO_D GPIO_1[24]): its picture stays the chip's default");
        else if (cam_problems < 0)
            check(0, $sformatf("the camera's configuration never finished: %0d SCCB writes, the last less than two frames before the end", cam_writes));
        else
            check(cam_problems == 0 && cam_errors == 0,
                  $sformatf("the camera model accepted the design's configuration (%0d writes, %0d SCCB errors, %0d differences from the course's camera code)",
                            cam_writes, cam_errors, cam_problems));
        check(chassis.commands > 0 && chassis.problems == startup_separator,
              sel(chassis.lines == 0, "the design sent the chassis nothing (GPIO_1[31], 115200 baud)",
                                      $sformatf("the chassis accepted all commands after the optional startup separator: %0d commands, %0d reported problems",
                                                chassis.commands, chassis.problems)));
        if (replaying) begin
            $display("REPLAY: %s for %0.1f s: LEDR = %b at the end, and the design's last command was %s (the mission's own checks do not apply to a replay)",
                     replay_file, max_s, LEDR, chassis.last_line);
            $finish;
        end
        mission_end();
        world.expect_end(chassis.x_m, chassis.y_m, chassis.heading_rad);     // the world file's expect lines
        foreach (world.exp_text[i]) check(world.exp_ok[i], world.exp_text[i]);
        if (summary == "") summary = (world.exp_text.size() > 0) ? $sformatf("the world file's %0d expect line(s)", world.exp_text.size())
                                                                : $sformatf("the robot drove %0.2f m and turned %0.1f deg", chassis.odometer_m, chassis.turned_rad / DEG);
        if (fails == 0) $display("PASS: %s (%0d checks)", summary, checks);
        else            $display("FAILED: %0d of %0d checks%s: %s", fails, checks,
                                 sel(STEER_SIGN < 0, " (the negative test: the steering sign is reversed, so this is the expected result)", ""), summary);
        $finish;
    end
endmodule
