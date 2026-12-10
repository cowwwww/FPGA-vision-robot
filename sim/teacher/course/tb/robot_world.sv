`timescale 1ns/1ps
/* verilator lint_off PROCASSINIT */
/* verilator lint_off IMPLICITSTATIC */
/* verilator lint_off WIDTHTRUNC */
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off UNUSEDSIGNAL */
/* verilator lint_off UNUSEDPARAM */
/* verilator lint_off BLKSEQ */
/* verilator lint_off REALCVT */
/* verilator lint_off WAITCONST */  // the file reader waits on a request that a bench without a world file never makes
/* verilator lint_off IMPURE */     // the functions kept as one copy in the C++ (no_inline_task): each is called by one process
// (This file is a simulation model. It is never synthesised, so the lint rules
//  that matter for synthesisable code are relaxed to keep your terminal clean.)
/*
 * ============================================================================
 *  robot_world.sv  --  What the robot's camera sees, given where the robot is
 * ============================================================================
 *
 *  WHAT IS THIS?
 *  -------------
 *  The camera model (ov7670_model.sv) shows whatever picture the testbench
 *  gives it. This model makes that picture depend on where the robot is. Given the
 *  chassis model's pose (x, y, heading), it works out what a forward-facing
 *  pinhole camera on the robot sees, and draws it into a picture the size of
 *  the camera's sensor array, once per camera frame:
 *
 *      ugv02_model --pose--> [ robot_world: rays from the lens into the world ] --picture--> ov7670_model --> your design
 *            ^                                                                                                  |
 *            +------------------------------------- {"T":11,"L":..,"R":..} -------------------------------------+
 *
 *  Turn the robot and the backdrop pans across the picture; drive towards the
 *  marker and it grows and stays where its bearing puts it; drive past it and
 *  it slides out of the side of the frame. That closes the loop: your design's
 *  commands move the chassis model, and the chassis model's pose changes what
 *  your design sees next.
 *
 *  THE WORLD
 *  ---------
 *    - a flat floor (z = 0) out to the horizon, warm grey with a faint 0.5 m
 *      grid that fades with distance, and any taped lines you add (add_tape):
 *      straight strips of tape, drawn in correct perspective;
 *    - vertical cylinders standing on the floor (add_cylinder): the marker and
 *      anything else, shaded so that they look round. A cylinder can wear a
 *      band of another colour (set_band: trousers, a bin's label) and can walk
 *      (a WALKER: add_walker and add_waypoint, from point to point at a speed);
 *    - balls (add_ball): spheres of any colour and size, lit from above, with a
 *      soft shadow on the floor. A ball can be rolled (it slows down at a
 *      constant rate until it stops) or thrown (it flies under gravity, bounces
 *      with a restitution, then rolls); set_motion says how and when;
 *    - a 360 degree backdrop at infinity: wall panels in muted colours with dark
 *      seams every 10 degrees, some windows, a black post due +x (azimuth 0)
 *      and a ceiling. Being at infinity it pans when the robot turns but never
 *      grows as it drives. No red, orange or strong green anywhere, so those
 *      are free for the things a design looks for.
 *    - WALLS, BOXES and CARDS (add_wall, add_box, add_card, add_room: upright
 *      blocks, drawn with flat faces; a card can carry bars across its face, like
 *      a barcode) and more on the floor: LINES of tape that bend and close
 *      (add_line), round or rectangular PATCHES of colour (add_disc, add_patch)
 *      and parking BAYS outlined in tape (add_bay);
 *    - range_ahead_mm(): the distance the ultrasonic sensor at the front of the
 *      robot would measure to the nearest object in its beam (cylinders, walkers,
 *      balls, walls, boxes and cards), for the hcsr04_model's distance_mm input
 *      (the backdrop is at infinity: no echo; a room's walls do echo). range_mm(port)
 *      does the same for each of up to three sensors (ports 1, 2 and 3: the world
 *      file's sonar lines say where each sits on the robot and which way it looks).
 *    - THE ROBOT'S OUTLINE: a rectangle (ROBOT_LENGTH_M x ROBOT_WIDTH_M, up to
 *      ROBOT_HEIGHT_M) around the turning centre. step() moves the balls and the
 *      walkers and checks the outline against every object: touching a ball
 *      kicks it (the robot is far heavier: the ball bounces off the robot's
 *      moving side with the ball's restitution); touching a cylinder, a walker,
 *      a wall, a box or a card is a CRASH. Balls bounce off walls, boxes and
 *      cards too; walkers walk through them. Every first touch is an EVENT (time, object, side of
 *      the robot, speed), narrated, and counted for a mission's checks
 *      (contacts_with(), first_contact_s(), crashes()). The chassis model does
 *      not know about any of it: the robot drives on through a post, as the
 *      narration says.
 *
 *  THE WORLD FILE (no SystemVerilog needed)
 *  --------------
 *  load("my.world", mistakes) reads a plain text file, one thing per line, each value
 *  named with its unit, '#' starting a comment:
 *      robot    x_m=0 y_m=0 heading_deg=0
 *      ball     name=pingpong x_m=1.2 y_m=-0.9 diameter_mm=40 colour=#FF7A1C speed_mps=0.45 heading_deg=90 start_s=0.5
 *      cylinder name=post x_m=2.0 y_m=0.6 diameter_mm=160 height_mm=400 colour=#3050C0
 *  The values on a thing's own line are plain numbers: one world, exactly. A
 *  range goes on a vary line (vary pingpong speed_mps=0.3..0.6 colour=+-20), and
 *  only a run with +seed=N uses it, drawing every range at random (the same N,
 *  the same draws); without a seed the vary lines are not used. That is how one
 *  design is tried against many worlds (robustness runs). Every kind, key,
 *  default and unit is in WORLD-FORMAT.md; a mistake is reported with its line
 *  number.
 *
 *  THE CAMERA (ASSUMED: each is a parameter; measure them on the robot)
 *  ----------
 *    HFOV_DEG        52     horizontal field of view across the 640 columns of
 *                           the VGA window (the OV7670 module's usual lens;
 *                           unmeasured on the course's modules)
 *    CAM_HEIGHT_M    0.20   lens height above the floor
 *    CAM_PITCH_DEG   0      tilt, positive = looking down
 *    CAM_FWD_M       0.10   lens ahead of the turning centre (the middle of the
 *                           axles), which is where the chassis model's pose is
 *    CAM_UPSIDE_DOWN 1      the module hangs upside down, as the course's register
 *                           list assumes (ov7670_config.sv: MVFP = 0x37, mirror +
 *                           flip). The picture is drawn onto the sensor rotated by
 *                           180 degrees about the lens axis, and the chip's mirror
 *                           and flip put it upright again. A design that forgets
 *                           MVFP sees the world upside down and left-right swapped,
 *                           exactly as it would on the robot.
 *    AXIS_COL/ROW    328, 242   the point of the 656 x 488 sensor array on the lens
 *                           axis: the centre of the window that the course's register
 *                           list selects (HSTART 160, VSTRT 10), in the camera
 *                           model's placement of windows on its array (the central
 *                           640 columns, 2 rows above the central 480). So a marker
 *                           dead ahead is in the middle of the course's picture.
 *  The world file's camera line changes the first four for a run (set_camera()).
 *  Square pixels, no lens distortion, no blur, no exposure or colour response
 *  (the camera model has none either), no rolling shutter: the whole picture is
 *  drawn from the pose at the start of the frame (VSYNC), so a fast turn does
 *  not smear or lean the way a real rolling shutter would.
 *
 *  HOW IT CONNECTS (the camera model needs no change)
 *  ---------------
 *  The camera model reads its picture from its array `scene_mem` when it is
 *  built with SCENE_FILE set. Once per frame, at the rising edge of VSYNC (the
 *  start of vertical blanking, about 20 lines before the first pixel), the
 *  bench draws the view and copies it in through a hierarchical reference:
 *
 *    ov7670_model #(.SCENE_FILE("tb/world_seed.hex"), .SCENE_W(328), .SCENE_H(244)) cam (...);
 *    robot_world  #(.SCENE_W(328), .SCENE_H(244)) world ();
 *    always @(posedge vsync) begin
 *        chassis.update();
 *        world.render(chassis.x_m, chassis.y_m, chassis.heading_rad);
 *        for (int i = 0; i < 328 * 244; i++) cam.video.scene_mem[i] = world.scene[i];
 *    end
 *    always #1ms begin                      // only for a world with things that move or can be hit
 *        chassis.update();
 *        world.step(chassis.x_m, chassis.y_m, chassis.heading_rad);
 *    end
 *
 *  SCENE_W x SCENE_H must match the camera model's. 328 x 244 is half the
 *  sensor array in each direction: each world pixel covers 2 x 2 sensor pixels,
 *  so an edge in a VGA picture lands within a pixel of where a full-resolution
 *  drawing would put it, at a quarter of the cost. The seed file only switches
 *  the camera model to scene_mem; its contents are replaced before the first
 *  pixel is read.
 *
 *  Set the world up at time 0 with load(), or add_cylinder(), add_tape(),
 *  add_ball() and add_walker(), then describe() prints it. bearing_deg() /
 *  range_m() / predict_columns() say where an object is relative to the camera,
 *  computed analytically (not by the renderer), which is what you can check the
 *  camera's output against. The model talks: every second of simulated time, and
 *  whenever an object enters or leaves the field of view, it says where the
 *  objects are; and whenever the robot touches one.
 *
 *  Like every model, it is only as right as its assumptions. What has met real
 *  hardware: the chassis numbers (measured on the floor, in ugv02_model.sv) and
 *  the camera's timing (frames timed on a board). The camera's pose and lens, the
 *  colours, the lighting and the ultrasonic beam are still ASSUMED. When the
 *  simulation and the robot disagree, the robot is right: measure, and change
 *  the parameters.
 * ============================================================================
 */
module robot_world #(
    parameter int  SCENE_W         = 328,      // the picture drawn: must equal the camera model's SCENE_W / SCENE_H
    parameter int  SCENE_H         = 244,
    parameter real HFOV_DEG        = 52.0,     // ASSUMED: horizontal field of view over the 640-column VGA window
    parameter real CAM_HEIGHT_M    = 0.20,     // ASSUMED: lens height
    parameter real CAM_PITCH_DEG   = 0.0,      // ASSUMED: tilt, positive = looking down
    parameter real CAM_FWD_M       = 0.10,     // ASSUMED: lens ahead of the turning centre
    parameter bit  CAM_UPSIDE_DOWN = 1,        // as the course's register list assumes (MVFP = 0x37)
    parameter real AXIS_COL        = 328.0,    // sensor-array column and row on the lens axis (continuous
    parameter real AXIS_ROW        = 242.0,    //   coordinates: pixel n spans n .. n+1)
    parameter real SONAR_FWD_M     = 0.12,     // ASSUMED: ultrasonic sensor ahead of the turning centre
    parameter real SONAR_HALF_DEG  = 15.0,     // ASSUMED: half-angle of its beam
    parameter real SONAR_MAX_M     = 4.5,      // RCWL-1601: 2 cm to 450 cm
    parameter real SONAR_HEIGHT_M  = 0.10,     // ASSUMED: the sensor's height (matters for balls: a cylinder fills the beam)
    parameter real SONAR_MAX_INC_DEG = 45.0,   // ASSUMED: a flat face is heard only where the beam meets it within this of square on
    parameter real ROBOT_LENGTH_M  = 0.252,    // the UGV02's outline, Waveshare's listing: 252 x 230 x 94 mm
    parameter real ROBOT_WIDTH_M   = 0.230,
    parameter real ROBOT_HEIGHT_M  = 0.20,     // ASSUMED: the chassis plus the board and the camera on top
    parameter real ROBOT_CENTRE_M  = 0.0,      // ASSUMED: the outline's centre, ahead of the turning centre
    parameter real GRAVITY_MPS2    = 9.81,
    parameter int  NARRATE_FRAMES  = 50,       // say where things are every this many frames (50 = 2 s at 25 fps)
    parameter bit  VERBOSE         = 1,
    parameter string NAME          = "WORLD"
) ();
    localparam real PI = 3.14159265358979, DEG = PI / 180.0;
    localparam int  ARRAY_W = 656, ARRAY_H = 488;    // the OV7670's sensor array (the camera model's)
    localparam int  N = SCENE_W * SCENE_H;
    localparam int  CYL = 0, BALL = 1, BLOCK = 2;    // the kinds of object (a BLOCK: a wall, a box or a card)
    // (The world file's parser, the physics, the narration and describe() say /*verilator no_inline_task*/: one copy of
    //  each in the C++, not one in every caller. The parser runs in this module's own process (load()). Copied into
    //  the benches, they were 2 MB more C++ and over 200 MB more memory to build, past what an Ed workspace has.)

    // ---- the picture -----------------------------------------------------------------
    logic [23:0] scene [0:N-1];                      // RGB888, row-major, as the camera model's scene_mem
    int frames = 0;                                  // pictures drawn

    // ---- the geometry in use: the parameters, unless the world file's camera, sonar or robot line changes them --------
    real hfov_deg = HFOV_DEG, cam_h = CAM_HEIGHT_M, cam_pitch = CAM_PITCH_DEG, cam_fwd = CAM_FWD_M;
    real sonar_fwd = SONAR_FWD_M, sonar_half = SONAR_HALF_DEG, sonar_h = SONAR_HEIGHT_M;   // port 1's (sp_* for 2 and 3)
    real rob_len = ROBOT_LENGTH_M, rob_wid = ROBOT_WIDTH_M, rob_ht = ROBOT_HEIGHT_M, rob_ctr = ROBOT_CENTRE_M;

    // ---- the world's contents -----------------------------------------------------------
    // Every object: a cylinder standing on the floor (a walker is a cylinder that moves) or a ball.
    real ox[$], oy[$], oz[$];                        // where: the centre on the floor plan; a ball's centre height (m)
    real orad[$], oht[$];                            // radius; a cylinder's height (m)
    logic [23:0] orgb[$];
    string oname[$];
    int  okind[$];                                   // CYL or BALL
    bit  in_view[$];                                 // for "has entered / left the field of view"
    real oblo[$], obhi[$]; logic [23:0] obrgb[$];    // a band of colour from oblo to obhi m up (none if oblo > obhi)
    bit  oecho[$];                                   // the ultrasonic sensor hears it
    real ovx[$], ovy[$], ovz[$];                     // velocity now (m/s)
    real olvx[$], olvy[$], olvz[$], ostart[$];       // velocity given at ostart (s): the throw, the roll, the walk's start
    bit  oheld[$];                                   // not released yet
    real odecel[$], orest[$];                        // a ball's rolling deceleration (m/s^2) and restitution
    int  obounce[$];                                 // a ball's bounces so far
    bit  otouch[$];                                  // touching the robot at the last step
    int  wfirst[$], wcount[$], wnext[$];             // a walker's waypoints: the first, how many, the one it walks to
    real wspeed[$], wpause[$], wwait[$];             // its speed, its pause at each waypoint, the pause left
    bit  wloop[$];                                   // back to the first waypoint after the last
    real wpx[$], wpy[$];                             // every walker's waypoints
    int  n_balls = 0;
    real tx0[$], ty0[$], tx1[$], ty1[$], tw[$];      // tapes: two ends and a width
    logic [23:0] trgb[$];
    real tlox[$], thix[$], tloy[$], thiy[$];         // each tape's bounding box, for a quick test before the exact one
    // BLOCKS (okind BLOCK): an upright box on the floor plan, its length along (bc, bs), half-length bhl and half-width
    // bhw, from bz0 up to oht; what it is (bsub: wall, box, card) and a card's bars across its front face
    real bc[$], bs[$], bhl[$], bhw[$], bz0[$];
    string bsub[$], bbars[$];
    logic [23:0] bbar_rgb[$];
    int  n_blocks = 0;
    // more floor marks: the joints of a line (discs of its colour, as high in the order as tape) and PATCHES (discs or
    // rectangles of colour, under the tapes; a later patch covers an earlier one)
    real jx[$], jy[$], jr[$]; logic [23:0] jrgb[$];
    bit  pdisc[$]; real pcx[$], pcy[$], pc[$], ps[$], phl[$], phw[$]; logic [23:0] prgb[$];
    real mk_lox = 1.0e30, mk_hix = -1.0e30, mk_loy = 1.0e30, mk_hiy = -1.0e30;   // every floor mark inside this box
    int  n_lines = 0, n_bays = 0;
    // THE ULTRASONIC SENSORS, up to three. Sensor 1 is always there: "front", at the front (sonar_* below), on J3
    // (TRIG GPIO_1[27], ECHO GPIO_1[29]) unless a sonar line moves it. More come from the world file's sonar lines,
    // each with its pins (trig=, echo=: J4 on the 2026 board is 35 and 34, the 2025 board's spare header 30 and 32).
    // Each: ahead of the turning centre, to its left, the way it looks (deg, + = to the left of ahead), its beam's
    // half-angle, its height.
    int  n_sonars = 1;
    bit  sp_moved = 0;                                   // sensor 1 named, moved or turned by a sonar line (for describe())
    real sp_fwd[1:3], sp_left[1:3] = '{0.0, 0.0, 0.0}, sp_ang[1:3] = '{0.0, 0.0, 0.0}, sp_half[1:3], sp_h[1:3];
    string sp_name[1:3] = '{"front", "", ""};
    int  sp_trig[1:3] = '{27, 0, 0}, sp_echo[1:3] = '{29, 0, 0};
    // ---- THE CAPTURE ZONE: a rectangle ahead of the robot's front face (cap_depth along, cap_width across; the robot
    //      line's capture_mm=depth,width). A ball whose centre enters it is CAPTURED, as by a scoop: from then on it
    //      travels with the robot, held where it was caught, and is no longer kicked or bounced.
    real cap_depth = 0.0, cap_width = 0.0;
    // ---- THE LIGHT (a light line): every colour the camera sees times gain, and times tint / 255 channel by channel (a
    //      dimmer or brighter room, a warmer or bluer lamp). gain 1 and a white tint (the default): the colours as given.
    real light_gain = 1.0; logic [23:0] light_tint = 24'hFFFFFF;
    // ---- an ultrasonic sensor's noise: each reading off by up to +-noise_mm (uniform), and with probability dropout no
    //      echo at all (the sonar line's noise_mm= and dropout=; the draws follow +seed)
    real sp_noise[1:3] = '{0.0, 0.0, 0.0}, sp_drop[1:3] = '{0.0, 0.0, 0.0};
    real sp_inc[1:3] = '{SONAR_MAX_INC_DEG, SONAR_MAX_INC_DEG, SONAR_MAX_INC_DEG};   // max_incidence_deg
    int unsigned noise_n = 0;
    bit  ocapt[$]; real ocf[$], ocl[$], ocap_t[$];
    bit  ohide[$];                                       // hidden (an event shows or hides it): not drawn, heard or touched
    bit  phide[$]; string pname[$];                      // the same for the patches, and their names
    // A BIN on the robot (the robot line's bin_mm=length,width, bin_height_m=, bin_fwd_m=): a ball whose centre comes
    // down through the bin's rim height, inside its opening, is caught (CAPTURED, as by the capture zone), out of sight.
    real bin_len = 0.0, bin_wid = 0.0, bin_h = -1.0, bin_fwd = -1.0e9;
    int  n_capt = 0;
    // ---- GATES (gate lines: an invisible segment on the floor, for expect contact=... through=...) and PLACES (bays and
    //      patches by name, for expect visit= and avoid=: inside one is being there)
    string gname[$]; real gx0[$], gy0[$], gx1[$], gy1[$];
    real cr_t[$]; int cr_k[$], cr_g[$];                  // every crossing of a gate by a thing: when, which, which gate
    string plname[$]; bit pldisc[$]; real plx[$], ply[$], plc[$], pls[$], plhl[$], plhw[$];
    // ---- EVENT lines: when a time comes or the robot gets somewhere, something happens (a ball is released)
    real evt_at[$], evt_val[$], evt_within[$]; string evt_var[$], evt_op[$], evt_near[$], evt_act[$], evt_target[$];
    bit  evt_done[$]; int evt_line[$];
    string evt_name[$];                                  // name= (by default event1, event2, ... in the file's order)
    real evt_fire_t[$], evt_react[$];                    // when it happened; the design's reaction time (-1: none yet)
    string last_cmd = "";                                // the last chassis command (T, L, R), for the reaction times
    int  n_cmd_changes = 0;
    // ---- EXPECT lines: the mission, in the world file. Each: its kind, its words, and what has been seen so far.
    string ex_kind[$], ex_name[$], ex_list[$]; real ex_v1[$], ex_v2[$], ex_v3[$]; int ex_n[$], ex_line[$];
    bit  ex_flag[$];
    real ex_t1[$], ex_t2[$], ex_m1[$];                   // a time, a second time, a running measure (min gap, samples in band)
    int  ex_c1[$], ex_c2[$];                             // counters (samples, things visited)
    real expect_max_s = -1.0;
    bit  expect_to_end = 0;                              // expect run_to_end=1: no ending early once the goals are met
    real rep_x[$], rep_y[$], rep_t[$];                   // positions the design reported (map_within_m)
    bit  exp_ok[$]; string exp_text[$];                  // the verdicts, for the bench's checks
    bit  ever_moved = 0;                                 // a wheel has turned (for ending early: after moving, still)
    real still_since = -1.0;                             // the robot standing still since (s), for stop_within_m
    real moved_m = 0.0, last_x = 0.0, last_y = 0.0; bit ex_started = 0;

    logic [23:0] floor_rgb = 24'h7C7062, horizon_rgb = 24'h9A9284, grid_rgb = 24'h5E5448;
    bit  grid_on = 1;
    real grid_step = 0.5, grid_half = 0.012;            // the grid (the tiles' grout): its step (m) and its lines' half-width (of a step)

    // ---- the world file (load()) -----------------------------------------------------------
    string wf_name = "";
    int    wf_line = 0, load_errors = -1;                // -1: no file loaded
    int unsigned seed = 0;
    string sampled = "";                                 // every value drawn from a range: "name:key=value ..."
    // its robot line, for the bench: the start pose, and the chassis's numbers (negative: the chassis model's own)
    real robot_x = 0.0, robot_y = 0.0, robot_heading_deg = 0.0;
    bit  robot_given = 0;
    real robot_v_step = -1.0, robot_track = -1.0, robot_tau = -1.0, robot_latency = -1.0;
    int  robot_deadband = -1;
    string toks[$];                                      // the words of the line being read

    // ---- things that move (step()), and the events: every first touch between the robot and an object ----------------
    real t_step = -1.0, rx_prev = 0.0, ry_prev = 0.0, rh_prev = 0.0;
    real gpx[$], gpy[$];                                 // where each thing was before this step (for the gates)
    real t_first = 0.0;                                  // the world's first step (an event's at_s counts from it)
    real rob_vx = 0.0, rob_vy = 0.0, rob_w = 0.0;        // the robot's velocity (m/s) and turning rate (rad/s), from its pose
    real ev_t[$], ev_speed[$]; int ev_k[$]; string ev_side[$];
    int  n_ball_hits_object = 0;

    // ---- the camera ------------------------------------------------------------------------
    real axis_col = AXIS_COL, axis_row = AXIS_ROW;   // set_axis() changes them
    real f_px;                                       // focal length in sensor pixels
    real rf [0:N-1], rl [0:N-1], ru [0:N-1];         // each world pixel's ray in the robot's frame (forward, left, up)
    // What does not change as the robot moves, worked out once per pixel: the ray's azimuth from the robot's heading
    // and its elevation (degrees), its horizontal length squared, and where it meets the floor: the distance along
    // the ray (or -1 for none) and the horizontal distance to that point.
    real az0 [0:N-1], el [0:N-1], a2 [0:N-1], tfl [0:N-1], dfl [0:N-1];
    bit  rays_ready = 0;

    function automatic real absr(input real v); return (v < 0.0) ? -v : v; endfunction
    function automatic real minr(input real a, input real b); return (a < b) ? a : b; endfunction
    function automatic real maxr(input real a, input real b); return (a > b) ? a : b; endfunction
    function automatic real wrap_pi(input real a);   // to -pi .. pi
        while (a > PI) a -= 2.0 * PI;
        while (a <= -PI) a += 2.0 * PI;
        return a;
    endfunction
    function automatic string sel(input bit c, input string a, input string b); return c ? a : b; endfunction
    function automatic string stamp();
        return $sformatf("[%s @%0.3f s]", NAME, $realtime / 1.0e9);
    endfunction
    function automatic real now_s(); return $realtime / 1.0e9; endfunction

    // Where each world pixel looks. A world pixel at sensor position (ax, ay) sees the ray through
    // normalised image coordinates (xn right, yn down) of the UPRIGHT camera; an upside-down module
    // sees the world rotated by 180 degrees about the lens axis.
    function automatic void init_rays();
        /*verilator no_inline_task*/
        real ax, ay, xn, yn, ph = cam_pitch * DEG;
        f_px = 320.0 / $tan(hfov_deg * DEG / 2.0);   // 640 columns span HFOV_DEG
        for (int j = 0; j < SCENE_H; j++)
            for (int i = 0; i < SCENE_W; i++) begin
                ax = (real'(i) + 0.5) * real'(ARRAY_W) / real'(SCENE_W);
                ay = (real'(j) + 0.5) * real'(ARRAY_H) / real'(SCENE_H);
                xn = (CAM_UPSIDE_DOWN ? (axis_col - ax) : (ax - axis_col)) / f_px;
                yn = (CAM_UPSIDE_DOWN ? (axis_row - ay) : (ay - axis_row)) / f_px;
                // forward = (cos p, 0, -sin p), up = (sin p, 0, cos p): the ray is forward - xn*left - yn*up
                rf[j * SCENE_W + i] = $cos(ph) - yn * $sin(ph);
                rl[j * SCENE_W + i] = -xn;
                ru[j * SCENE_W + i] = -$sin(ph) - yn * $cos(ph);
            end
        for (int k = 0; k < N; k++) begin
            a2[k]  = rf[k] * rf[k] + rl[k] * rl[k];
            az0[k] = $atan2(rl[k], rf[k]) / DEG;             // turning the robot adds its heading to this
            el[k]  = $atan2(ru[k], $sqrt(a2[k])) / DEG;
            tfl[k] = (ru[k] < 0.0) ? cam_h / -ru[k] : -1.0;
            dfl[k] = (ru[k] < 0.0) ? tfl[k] * $sqrt(a2[k]) : 0.0;
        end
        rays_ready = 1;
    endfunction

    // Move the lens axis on the sensor (for a camera configured with a different window).
    function automatic void set_axis(input real col, input real row);
        axis_col = col; axis_row = row; init_rays();
        if (VERBOSE) $display("%s lens axis now at sensor column %0.1f, row %0.1f", stamp(), col, row);
    endfunction

    // The camera mounted differently: height (m), pitch (deg, + down), field of view (deg), ahead of the turning centre (m).
    function automatic void set_camera(input real height, input real pitch_deg, input real hfov, input real fwd);
        cam_h = height; cam_pitch = pitch_deg; hfov_deg = hfov; cam_fwd = fwd;
        rays_ready = 0;                                       // the rays are worked out again before the next picture
    endfunction

    // ---- building the world ------------------------------------------------------------------
    // Every object gets every attribute; the add_ functions and the setters below fill them in.
    function automatic int new_object(input int kind, input real x, input real y, input real z, input real radius,
                                      input real height, input logic [23:0] rgb, input string name);
        ox.push_back(x); oy.push_back(y); oz.push_back(z); orad.push_back(radius); oht.push_back(height);
        orgb.push_back(rgb); oname.push_back(name); okind.push_back(kind); in_view.push_back(0);
        oblo.push_back(1.0); obhi.push_back(0.0); obrgb.push_back(rgb); oecho.push_back(1);
        ovx.push_back(0.0); ovy.push_back(0.0); ovz.push_back(0.0);
        olvx.push_back(0.0); olvy.push_back(0.0); olvz.push_back(0.0); ostart.push_back(0.0); oheld.push_back(0);
        odecel.push_back(0.03); orest.push_back(0.85); obounce.push_back(0); otouch.push_back(0);
        wfirst.push_back(-1); wcount.push_back(0); wnext.push_back(0);
        wspeed.push_back(0.0); wpause.push_back(0.0); wwait.push_back(0.0); wloop.push_back(0);
        bc.push_back(1.0); bs.push_back(0.0); bhl.push_back(0.0); bhw.push_back(0.0); bz0.push_back(0.0);
        bsub.push_back(""); bbars.push_back(""); bbar_rgb.push_back(24'h141414);
        ocapt.push_back(0); ocf.push_back(0.0); ocl.push_back(0.0); ocap_t.push_back(-1.0); ohide.push_back(0);
        if (kind == BALL) n_balls++;
        if (kind == BLOCK) n_blocks++;
        return ox.size() - 1;
    endfunction

    function automatic int add_cylinder(input real x, input real y, input real radius, input real height,
                                        input logic [23:0] rgb, input string name);
        return new_object(CYL, x, y, 0.0, radius, height, rgb, name);
    endfunction
    function automatic void add_tape(input real x0, input real y0, input real x1, input real y1,
                                     input real width, input logic [23:0] rgb);
        tx0.push_back(x0); ty0.push_back(y0); tx1.push_back(x1); ty1.push_back(y1); tw.push_back(width); trgb.push_back(rgb);
        tlox.push_back(minr(x0, x1) - width); thix.push_back(maxr(x0, x1) + width);
        tloy.push_back(minr(y0, y1) - width); thiy.push_back(maxr(y0, y1) + width);
        mark_box(minr(x0, x1) - width, maxr(x0, x1) + width, minr(y0, y1) - width, maxr(y0, y1) + width);
    endfunction
    function automatic void mark_box(input real lox, input real hix, input real loy, input real hiy);
        mk_lox = minr(mk_lox, lox); mk_hix = maxr(mk_hix, hix); mk_loy = minr(mk_loy, loy); mk_hiy = maxr(mk_hiy, hiy);
    endfunction

    // A LINE of tape through points (px[i], py[i]), width wide: straight strips between them, and round joints so
    // that a bend has no notch; with loop, from the last point back to the first.
    function automatic void add_line(input real pxs[$], input real pys[$], input real width, input logic [23:0] rgb, input bit loop);
        int n = pxs.size();
        for (int i = 0; i + 1 < n; i++) add_tape(pxs[i], pys[i], pxs[i + 1], pys[i + 1], width, rgb);
        if (loop && n > 2) add_tape(pxs[n - 1], pys[n - 1], pxs[0], pys[0], width, rgb);
        for (int i = (loop ? 0 : 1); i < (loop ? n : n - 1); i++) begin
            jx.push_back(pxs[i]); jy.push_back(pys[i]); jr.push_back(width / 2.0); jrgb.push_back(rgb);
        end
        n_lines++;
    endfunction
    // A round PATCH of colour on the floor (a weed, a spot), and a rectangular one (length along heading).
    function automatic void add_disc(input real x, input real y, input real radius, input logic [23:0] rgb);
        pdisc.push_back(1); pcx.push_back(x); pcy.push_back(y); pc.push_back(1.0); ps.push_back(0.0);
        phl.push_back(radius); phw.push_back(radius); prgb.push_back(rgb); phide.push_back(0); pname.push_back("");
        mark_box(x - radius, x + radius, y - radius, y + radius);
    endfunction
    function automatic void add_patch(input real x, input real y, input real length, input real width, input real heading_rad,
                                      input logic [23:0] rgb);
        real r = $sqrt(length * length + width * width) / 2.0;
        pdisc.push_back(0); pcx.push_back(x); pcy.push_back(y); pc.push_back($cos(heading_rad)); ps.push_back($sin(heading_rad));
        phl.push_back(length / 2.0); phw.push_back(width / 2.0); prgb.push_back(rgb); phide.push_back(0); pname.push_back("");
        mark_box(x - r, x + r, y - r, y + r);
    endfunction
    // A parking BAY outlined in tape: depth along heading (the way a robot drives in), width across, the outline's
    // tape line_w wide inside the bay's size; open = 1: no tape across the entrance (the side the robot comes from).
    function automatic void add_bay(input real x, input real y, input real heading_rad, input real depth, input real width,
                                    input real line_w, input logic [23:0] rgb, input bit open);
        real c = $cos(heading_rad), s = $sin(heading_rad), hd = depth / 2.0 - line_w / 2.0, hw = width / 2.0 - line_w / 2.0;
        real fx = x + hd * c, fy = y + hd * s, bx = x - hd * c, by = y - hd * s;     // the far (back) and near (entrance) ends
        add_tape(fx - hw * s, fy + hw * c, fx + hw * s, fy - hw * c, line_w, rgb);   // the back
        add_tape(bx - hw * s, by + hw * c, fx - hw * s, fy + hw * c, line_w, rgb);   // the left side
        add_tape(bx + hw * s, by - hw * c, fx + hw * s, fy - hw * c, line_w, rgb);   // the right side
        if (!open) add_tape(bx - hw * s, by + hw * c, bx + hw * s, by - hw * c, line_w, rgb);
        n_bays++;
    endfunction

    // A BLOCK: an upright box, its centre (x, y) on the floor plan, length along heading, width across, from z0 up to
    // z0 + height. Its bounding radius (orad) is what the narration and the quick tests use.
    function automatic int add_block(input string sub, input real x, input real y, input real length, input real width,
                                     input real z0, input real height, input real heading_rad, input logic [23:0] rgb,
                                     input string name);
        int k = new_object(BLOCK, x, y, 0.0, $sqrt(length * length + width * width) / 2.0, z0 + height, rgb, name);
        bc[k] = $cos(heading_rad); bs[k] = $sin(heading_rad); bhl[k] = length / 2.0; bhw[k] = width / 2.0; bz0[k] = z0;
        bsub[k] = sub;
        return k;
    endfunction
    // A WALL from (x0, y0) to (x1, y1) along its middle, height high, thick thick.
    function automatic int add_wall(input real x0, input real y0, input real x1, input real y1, input real height,
                                    input real thick, input logic [23:0] rgb, input string name);
        return add_block("wall", (x0 + x1) / 2.0, (y0 + y1) / 2.0, $sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0)), thick,
                         0.0, height, $atan2(y1 - y0, x1 - x0), rgb, name);
    endfunction
    // A ROOM: four walls whose inside faces run along x = x0, x = x1, y = y0 and y = y1; they overlap at the corners.
    function automatic void add_room(input real x0, input real y0, input real x1, input real y1, input real height,
                                     input real thick, input logic [23:0] rgb, input string name);
        real h = thick / 2.0;
        void'(add_block("wall", (x0 + x1) / 2.0, y1 + h, x1 - x0 + 2.0 * thick, thick, 0.0, height, 0.0, rgb, {name, "_north"}));
        void'(add_block("wall", (x0 + x1) / 2.0, y0 - h, x1 - x0 + 2.0 * thick, thick, 0.0, height, 0.0, rgb, {name, "_south"}));
        void'(add_block("wall", x1 + h, (y0 + y1) / 2.0, y1 - y0, thick, 0.0, height, PI / 2.0, rgb, {name, "_east"}));
        void'(add_block("wall", x0 - h, (y0 + y1) / 2.0, y1 - y0, thick, 0.0, height, PI / 2.0, rgb, {name, "_west"}));
    endfunction
    // A CARD: a thin panel standing at (x, y) and facing facing_rad (the way its front looks), width wide, its bottom
    // edge `above` over the floor; bars: a string of 0 and 1, equal stripes across its front face from left to right as
    // seen from the front (1: bar_rgb, 0: its colour), like a barcode.
    function automatic int add_card(input real x, input real y, input real width, input real height, input real above,
                                    input real facing_rad, input logic [23:0] rgb, input string bars, input logic [23:0] bar_rgb,
                                    input string name);
        int k = add_block("card", x, y, width, 0.005, above, height, facing_rad + PI / 2.0, rgb, name);
        bbars[k] = bars; bbar_rgb[k] = bar_rgb;
        return k;
    endfunction
    function automatic bit is_block(input int k); return okind[k] == BLOCK; endfunction
    // A place by name (a bay or a patch: inside it, the robot is "at" it, for expect visit= and avoid=).
    function automatic void add_place(input string name, input bit disc, input real x, input real y, input real heading_rad,
                                      input real half_l, input real half_w);
        plname.push_back(name); pldisc.push_back(disc); plx.push_back(x); ply.push_back(y);
        plc.push_back($cos(heading_rad)); pls.push_back($sin(heading_rad)); plhl.push_back(half_l); plhw.push_back(half_w);
    endfunction
    // Ultrasonic sensor k (1 to 3; k = n_sonars + 1 adds one): ahead of the turning centre (m), to its left (m),
    // looking angle_deg to the left of ahead, its beam's half-angle (deg), its height (m), and its pins (GPIO_1 numbers).
    function automatic void set_sonar(input int k, input string name, input real fwd, input real left, input real angle_deg,
                                      input real half_deg, input real height, input int trig, input int echo);
        if (k == 1) begin sonar_fwd = fwd; sonar_half = half_deg; sonar_h = height; sp_moved = 1; end
        if (k > n_sonars) n_sonars = k;
        sp_name[k] = name; sp_fwd[k] = fwd; sp_left[k] = left; sp_ang[k] = angle_deg;
        sp_half[k] = half_deg; sp_h[k] = height; sp_trig[k] = trig; sp_echo[k] = echo;
    endfunction
    function automatic bit has_sonar(input int k); return k >= 1 && k <= n_sonars; endfunction
    // Are these pins free of the other sensors (all but sensor k)? Is a TRIG pin unused?
    function automatic bit pins_free(input int k, input int trig, input int echo);
        for (int j = 1; j <= n_sonars; j++) if (j != k && (sp_trig[j] == trig || sp_echo[j] == echo)) return 0;
        return 1;
    endfunction
    function automatic bit pin_free(input int trig);
        for (int j = 1; j <= n_sonars; j++) if (sp_trig[j] == trig) return 0;
        return 1;
    endfunction
    // The sensor whose name is n (0: none).
    function automatic int sonar_called(input string n);
        for (int k = 1; k <= n_sonars; k++) if (sp_name[k] == n) return k;
        return 0;
    endfunction

    // A ball of the given diameter (m), its lowest point `above` m over the floor (0: on the floor), at rest until set_motion().
    function automatic int add_ball(input real x, input real y, input real above, input real diameter,
                                    input logic [23:0] rgb, input string name);
        return new_object(BALL, x, y, above + diameter / 2.0, diameter / 2.0, diameter, rgb, name);
    endfunction
    // From start_s on, the ball (or walker) moves: speed (m/s) towards heading_deg (0 = +x, 90 = +y), and up at up_mps.
    // A ball on the floor rolls, slowing by its rolling deceleration; one with up_mps > 0 or above the floor flies.
    function automatic void set_motion(input int k, input real speed, input real heading_deg, input real up_mps, input real start_s);
        olvx[k] = speed * $cos(heading_deg * DEG); olvy[k] = speed * $sin(heading_deg * DEG); olvz[k] = up_mps;
        ostart[k] = start_s; oheld[k] = 1;
    endfunction
    // How a ball slows on the floor (m/s^2) and how much of its speed it keeps in a bounce (0..1).
    function automatic void set_ball_physics(input int k, input real roll_decel, input real restitution);
        odecel[k] = roll_decel; orest[k] = restitution;
    endfunction
    // A walker: a cylinder that walks from its start to each waypoint in turn at speed_mps, pausing pause_s at each,
    // from start_s on (and, with loop, round again).
    function automatic int add_walker(input real x, input real y, input real radius, input real height, input logic [23:0] rgb,
                                      input string name, input real speed, input real pause_s, input bit loop, input real start_s);
        int k = new_object(CYL, x, y, 0.0, radius, height, rgb, name);
        wfirst[k] = wpx.size(); wspeed[k] = speed; wpause[k] = pause_s; wloop[k] = loop; ostart[k] = start_s; oheld[k] = 1;
        return k;
    endfunction
    function automatic void add_waypoint(input int k, input real x, input real y);
        wpx.push_back(x); wpy.push_back(y); wcount[k]++;
    endfunction
    // A band of another colour round a cylinder, from lo_m to hi_m above the floor (a person's trousers, a label).
    function automatic void set_band(input int k, input real lo_m, input real hi_m, input logic [23:0] rgb);
        oblo[k] = lo_m; obhi[k] = hi_m; obrgb[k] = rgb;
    endfunction
    function automatic void set_echo(input int k, input bit on); oecho[k] = on; endfunction
    function automatic bit is_walker(input int k); return wfirst[k] >= 0; endfunction
    function automatic bit is_ball(input int k); return okind[k] == BALL; endfunction

    // The object called `name`, or -1.
    function automatic int find(input string name);
        foreach (ox[k]) if (oname[k] == name) return k;
        return -1;
    endfunction

    function automatic void describe();
        /*verilator no_inline_task*/
        $display("%s the world: a floor with a 0.5 m grid, a 360-degree backdrop at infinity (black post at azimuth 0), %0d cylinder(s), %0d tape(s)%s",
                 stamp(), ox.size() - n_balls - n_blocks, tx0.size(),
                 sel(n_blocks + n_lines + n_bays + pcx.size() > 0, $sformatf(" (with %0d line(s) and %0d bay(s) made of tape), %0d wall(s), box(es) and card(s), %0d patch(es)",
                                                                             n_lines, n_bays, n_blocks, pcx.size()), ""));
        foreach (ox[k]) if (okind[k] == CYL && !is_walker(k))
            $display("%s   cylinder %0d \"%s\": centre (%0.2f, %0.2f) m, diameter %0.2f m, height %0.2f m, colour #%06x%s%s",
                     stamp(), k, oname[k], ox[k], oy[k], 2.0 * orad[k], oht[k], orgb[k],
                     sel(oblo[k] <= obhi[k], $sformatf(", a band of #%06x from %0.2f to %0.2f m up", obrgb[k], oblo[k], obhi[k]), ""),
                     sel(oecho[k], "", ", no echo"));
        foreach (ox[k]) if (is_walker(k)) begin
            $display("%s   walker %0d \"%s\": starts at (%0.2f, %0.2f) m, diameter %0.2f m, height %0.2f m, colour #%06x%s; walks at %0.2f m/s from %0.2f s, through %0d waypoint(s)%s%s",
                     stamp(), k, oname[k], ox[k], oy[k], 2.0 * orad[k], oht[k], orgb[k],
                     sel(oblo[k] <= obhi[k], $sformatf(", a band of #%06x from %0.2f to %0.2f m up", obrgb[k], oblo[k], obhi[k]), ""),
                     wspeed[k], ostart[k], wcount[k], sel(wpause[k] > 0.0, $sformatf(", pausing %0.1f s at each", wpause[k]), ""),
                     sel(wloop[k], ", round and round", ""));
            for (int i = 0; i < wcount[k]; i++)
                $display("%s     waypoint %0d: (%0.2f, %0.2f) m", stamp(), i + 1, wpx[wfirst[k] + i], wpy[wfirst[k] + i]);
        end
        foreach (ox[k]) if (okind[k] == BALL)
            $display("%s   ball %0d \"%s\": centre (%0.2f, %0.2f) m, %0.3f m up, diameter %0.0f mm, colour #%06x; %s; rolling deceleration %0.3f m/s^2, restitution %0.2f%s",
                     stamp(), k, oname[k], ox[k], oy[k], oz[k], 2000.0 * orad[k], orgb[k],
                     sel(!oheld[k], "at rest", $sformatf("at %0.2f s: %0.2f m/s towards %0.1f deg%s", ostart[k], $sqrt(olvx[k] * olvx[k] + olvy[k] * olvy[k]),
                                                         $atan2(olvy[k], olvx[k]) / DEG, sel(olvz[k] != 0.0, $sformatf(", %0.2f m/s up", olvz[k]), ""))),
                     odecel[k], orest[k], sel(oecho[k], "", ", no echo"));
        foreach (tx0[k]) $display("%s   tape %0d: (%0.2f, %0.2f) to (%0.2f, %0.2f) m, %0.0f mm wide, colour #%06x",
                                  stamp(), k, tx0[k], ty0[k], tx1[k], ty1[k], tw[k] * 1000.0, trgb[k]);
        foreach (ox[k]) if (okind[k] == BLOCK) begin
            if (bsub[k] == "wall")
                $display("%s   wall %0d \"%s\": from (%0.3f, %0.3f) to (%0.3f, %0.3f) m, %0.0f mm high, %0.0f mm thick, colour #%06x%s",
                         stamp(), k, oname[k], ox[k] - bhl[k] * bc[k], oy[k] - bhl[k] * bs[k], ox[k] + bhl[k] * bc[k], oy[k] + bhl[k] * bs[k],
                         1000.0 * oht[k], 2000.0 * bhw[k], orgb[k], sel(oecho[k], "", ", no echo"));
            else if (bsub[k] == "box")
                $display("%s   box %0d \"%s\": centre (%0.3f, %0.3f) m, %0.0f x %0.0f mm, %0.0f mm high, heading %0.1f deg, colour #%06x%s",
                         stamp(), k, oname[k], ox[k], oy[k], 2000.0 * bhl[k], 2000.0 * bhw[k], 1000.0 * oht[k], $atan2(bs[k], bc[k]) / DEG,
                         orgb[k], sel(oecho[k], "", ", no echo"));
            else
                $display("%s   card %0d \"%s\": centre (%0.3f, %0.3f) m, %0.0f mm wide, %0.0f mm high, %0.0f mm up, facing %0.1f deg, colour #%06x%s%s",
                         stamp(), k, oname[k], ox[k], oy[k], 2000.0 * bhl[k], 1000.0 * (oht[k] - bz0[k]), 1000.0 * bz0[k],
                         $atan2(bs[k], bc[k]) / DEG - 90.0, orgb[k], sel(bbars[k] != "", $sformatf(", bars %s in #%06x", bbars[k], bbar_rgb[k]), ""),
                         sel(oecho[k], "", ", no echo"));
        end
        foreach (pcx[k])
            if (pdisc[k]) $display("%s   patch %0d: a disc at (%0.3f, %0.3f) m, %0.0f mm across, colour #%06x", stamp(), k, pcx[k], pcy[k], 2000.0 * phl[k], prgb[k]);
            else $display("%s   patch %0d: a rectangle at (%0.3f, %0.3f) m, %0.0f x %0.0f mm, heading %0.1f deg, colour #%06x", stamp(), k, pcx[k], pcy[k],
                          2000.0 * phl[k], 2000.0 * phw[k], $atan2(ps[k], pc[k]) / DEG, prgb[k]);
        if (bin_len > 0.0) $display("%s   the bin: an opening %0.0f x %0.0f mm, its middle %0.3f m ahead of the turning centre, its rim %0.3f m up (a ball that comes down into it is caught)",
                                    stamp(), bin_len * 1000.0, bin_wid * 1000.0, bin_ctr(), bin_rim());
        foreach (evt_name[e]) if (evt_act[e] == "show") $display("%s   \"%s\" is hidden until the event \"%s\"", stamp(), evt_target[e], evt_name[e]);
        if (cap_depth > 0.0) $display("%s   the capture zone: %0.0f mm ahead of the robot's front, %0.0f mm wide (a ball that comes into it is caught and carried)",
                                      stamp(), 1000.0 * cap_depth, 1000.0 * cap_width);
        foreach (gname[g]) $display("%s   gate %0d \"%s\": from (%0.3f, %0.3f) to (%0.3f, %0.3f) m", stamp(), g, gname[g], gx0[g], gy0[g], gx1[g], gy1[g]);
        foreach (evt_act[e]) $display("%s   event \"%s\" (line %0d): %s \"%s\" %s", stamp(), evt_name[e], evt_line[e], evt_act[e], evt_target[e],
                                      (evt_at[e] >= 0.0) ? $sformatf("at %0.2f s", evt_at[e])
                                      : (evt_near[e] != "") ? $sformatf("when the robot is within %0.2f m of \"%s\"", evt_within[e], evt_near[e])
                                      : $sformatf("when %s %s %0.3f", evt_var[e], evt_op[e], evt_val[e]));
        foreach (ex_kind[e]) $display("%s   expect (line %0d): %s %s%s", stamp(), ex_line[e], ex_kind[e], ex_name[e],
                                      (ex_list[e] != "") ? {" ", ex_list[e]} : "");
        if (light_gain != 1.0 || light_tint != 24'hFFFFFF)
            $display("%s   the light: every colour the camera sees times %0.2f, tinted #%06x", stamp(), light_gain, light_tint);
        if (n_sonars > 1 || sp_moved)
            for (int k = 1; k <= n_sonars; k++)
                $display("%s   sonar %0d \"%s\": on the robot at (%0.3f, %0.3f) m (ahead, left of the turning centre), looking %0.1f deg left of ahead, %0.2f m up, beam +-%0.1f deg, TRIG GPIO_1[%0d], ECHO GPIO_1[%0d]",
                         stamp(), k, sp_name[k], (k == 1) ? sonar_fwd : sp_fwd[k], sp_left[k], sp_ang[k], (k == 1) ? sonar_h : sp_h[k],
                         (k == 1) ? sonar_half : sp_half[k], sp_trig[k], sp_echo[k]);
        $display("%s   camera: %0.0f deg wide, %0.2f m high, pitch %0.1f deg, %0.2f m ahead of the turning centre, %s, lens axis at sensor (%0.1f, %0.1f); picture drawn at %0d x %0d",
                 stamp(), hfov_deg, cam_h, cam_pitch, cam_fwd, sel(CAM_UPSIDE_DOWN, "upside down (needs MVFP mirror + flip)", "upright"),
                 axis_col, axis_row, SCENE_W, SCENE_H);
        if (n_balls > 0 || wpx.size() > 0 || load_errors >= 0)
            $display("%s   the robot's outline: %0.0f x %0.0f mm, %0.0f mm high, centred %0.0f mm ahead of the turning centre; the ultrasonic sensor %0.2f m ahead, %0.2f m up, beam +-%0.0f deg",
                     stamp(), 1000.0 * rob_len, 1000.0 * rob_wid, 1000.0 * rob_ht, 1000.0 * rob_ctr, sonar_fwd, sonar_h, sonar_half);
    endfunction

    // ---- colours -------------------------------------------------------------------------------
    function automatic logic [23:0] scale_rgb(input logic [23:0] c, input real k);
        /*verilator no_inline_task*/
        int r = int'(real'(c[23:16]) * k), g = int'(real'(c[15:8]) * k), b = int'(real'(c[7:0]) * k);
        r = (r > 255) ? 255 : r; g = (g > 255) ? 255 : g; b = (b > 255) ? 255 : b;
        return {r[7:0], g[7:0], b[7:0]};
    endfunction
    function automatic logic [23:0] mix_rgb(input logic [23:0] a, input logic [23:0] b, input real w);   // (1-w) a + w b
        /*verilator no_inline_task*/
        int r = int'(real'(a[23:16]) * (1.0 - w) + real'(b[23:16]) * w);
        int g = int'(real'(a[15:8])  * (1.0 - w) + real'(b[15:8])  * w);
        int c = int'(real'(a[7:0])   * (1.0 - w) + real'(b[7:0])   * w);
        return {r[7:0], g[7:0], c[7:0]};
    endfunction

    // The backdrop, by world azimuth and elevation (degrees).
    function automatic logic [23:0] backdrop(input real az, input real el);
        /*verilator no_inline_task*/
        int panel; real frac;
        if (el > 22.0) return mix_rgb(24'hB8C0C8, 24'hD8DEE4, minr(1.0, (el - 22.0) / 20.0));   // ceiling
        if (az < 0.75 || az > 359.25) return 24'h101010;                                         // the black post, due +x
        panel = int'($floor(az / 10.0)); frac = az - 10.0 * real'(panel);
        if (frac < 0.4 || frac > 9.6) return 24'h404448;                                          // seams every 10 degrees
        if (el < 1.5) return 24'h504C48;                                                          // skirting
        if (panel % 3 == 1 && el > 6.0 && el < 16.0 && frac > 2.5 && frac < 7.5) return 24'hE8EEF2;  // windows
        case ((panel * 7) % 12)
            0: return 24'hA8B8C8;  1: return 24'hC8C0A8;  2: return 24'h98B0A0;  3: return 24'hD0D0C8;
            4: return 24'h8898B0;  5: return 24'hB8B090;  6: return 24'h90A8B8;  7: return 24'hC0C8B8;
            8: return 24'hA0A098;  9: return 24'hB0B8D0; 10: return 24'h88A090; default: return 24'hC8C8D0;
        endcase
    endfunction

    // The floor at (x, y), seen from distance d (m), before any shadow.
    function automatic logic [23:0] floor_base(input real x, input real y, input real d);
        real ux, uy, l2, t, qx, qy, gx, gy, fade, u, v;
        bit  in_marks = x >= mk_lox && x <= mk_hix && y >= mk_loy && y <= mk_hiy;
        if (in_marks) foreach (tx0[k]) begin                         // tape: within half its width of the strip's centre line
            if (x < tlox[k] || x > thix[k] || y < tloy[k] || y > thiy[k]) continue;
            ux = tx1[k] - tx0[k]; uy = ty1[k] - ty0[k]; l2 = ux * ux + uy * uy;
            t = (l2 > 0.0) ? ((x - tx0[k]) * ux + (y - ty0[k]) * uy) / l2 : 0.0;
            t = maxr(0.0, minr(1.0, t));
            qx = x - (tx0[k] + t * ux); qy = y - (ty0[k] + t * uy);
            if (qx * qx + qy * qy <= tw[k] * tw[k] / 4.0) return trgb[k];
        end
        if (in_marks) begin
            foreach (jx[k]) if ((x - jx[k]) * (x - jx[k]) + (y - jy[k]) * (y - jy[k]) <= jr[k] * jr[k]) return jrgb[k];   // a line's joints
            for (int k = pcx.size() - 1; k >= 0; k--) begin          // the patches: the last one given on top
                if (phide[k]) continue;
                qx = x - pcx[k]; qy = y - pcy[k];
                if (pdisc[k]) begin if (qx * qx + qy * qy <= phl[k] * phl[k]) return prgb[k]; end
                else begin
                    u = qx * pc[k] + qy * ps[k]; v = -qx * ps[k] + qy * pc[k];
                    if (absr(u) <= phl[k] && absr(v) <= phw[k]) return prgb[k];
                end
            end
        end
        fade = 1.0 / (1.0 + d / 2.0);                                // lighter towards the horizon
        gx = absr(x / grid_step - $floor(x / grid_step + 0.5)); gy = absr(y / grid_step - $floor(y / grid_step + 0.5));
        if (grid_on && d < 3.0 && (gx < grid_half || gy < grid_half))  // the grid: gone by 3 m, where its 12 mm lines
            return mix_rgb(floor_rgb, grid_rgb, 0.6 * (1.0 - d / 3.0));      // would be a fraction of a pixel wide
        return mix_rgb(floor_rgb, horizon_rgb, 1.0 - fade);
    endfunction

    // The floor with the balls' shadows: soft, under each ball, larger and fainter the higher the ball is.
    function automatic logic [23:0] floor_at(input real x, input real y, input real d);
        real k = 1.0, q2, hb, rs;
        logic [23:0] c;
        c = floor_base(x, y, d);
        if (n_balls == 0) return c;
        foreach (ox[b]) if (okind[b] == BALL && !ohide[b]) begin
            hb = maxr(0.0, oz[b] - orad[b]);                         // the ball's lowest point above the floor
            rs = orad[b] * (1.15 + 2.0 * hb / (hb + 0.5));
            q2 = (x - ox[b]) * (x - ox[b]) + (y - oy[b]) * (y - oy[b]);
            if (q2 < rs * rs) k = k * (1.0 - 0.6 * (1.0 - $sqrt(q2) / rs) * (0.25 / (0.25 + hb)));
        end
        return (k < 1.0) ? scale_rgb(c, k) : c;
    endfunction

    // ---- one ray: world pixel i, from the lens at (px, py, pz) in direction (dx, dy, dz) ---------------
    // The light for the balls: from above, a little behind the +x direction (a unit vector).
    localparam real LX = -0.25, LY = 0.15, LZ = 0.956;
    function automatic logic [23:0] trace(input int i, input real px, input real py, input real pz, input real dx, input real dy, input real dz,
                                          input real heading_deg);
        real t_best = 1.0e30, a, b, c0, disc, t, z, tt, qx, qy, qz, nx, ny, nz, hx, hy, shade, dxy, aa;
        real pu, pv, du, dv, t0, t1, ta, tb, su;
        int hit = -1, face = 0, f0; bit top = 0;
        int nbar, ib;
        a = a2[i];
        foreach (ox[k]) begin
            if (ohide[k]) continue;
            if (okind[k] == BLOCK) begin                             // an upright box: the slabs along its length, across, and up
                qx = px - ox[k]; qy = py - oy[k];
                pu = qx * bc[k] + qy * bs[k]; pv = -qx * bs[k] + qy * bc[k];
                du = dx * bc[k] + dy * bs[k]; dv = -dx * bs[k] + dy * bc[k];
                t0 = -1.0e30; t1 = 1.0e30; f0 = 0;
                if (absr(du) < 1.0e-12) begin if (absr(pu) > bhl[k]) continue; end
                else begin
                    ta = (-bhl[k] - pu) / du; tb = (bhl[k] - pu) / du;
                    if (ta > tb) begin tt = ta; ta = tb; tb = tt; end
                    if (ta > t0) begin t0 = ta; f0 = (du > 0.0) ? -1 : 1; end
                    if (tb < t1) t1 = tb;
                end
                if (absr(dv) < 1.0e-12) begin if (absr(pv) > bhw[k]) continue; end
                else begin
                    ta = (-bhw[k] - pv) / dv; tb = (bhw[k] - pv) / dv;
                    if (ta > tb) begin tt = ta; ta = tb; tb = tt; end
                    if (ta > t0) begin t0 = ta; f0 = (dv > 0.0) ? -2 : 2; end
                    if (tb < t1) t1 = tb;
                end
                if (absr(dz) < 1.0e-12) begin if (pz < bz0[k] || pz > oht[k]) continue; end
                else begin
                    ta = (bz0[k] - pz) / dz; tb = (oht[k] - pz) / dz;
                    if (ta > tb) begin tt = ta; ta = tb; tb = tt; end
                    if (ta > t0) begin t0 = ta; f0 = (dz > 0.0) ? -3 : 3; end
                    if (tb < t1) t1 = tb;
                end
                if (t1 < t0 || t0 <= 0.0 || t0 >= t_best) continue;  // missed, the lens inside it, or something nearer
                t_best = t0; hit = k; face = f0; top = 0;
                continue;
            end
            if (okind[k] == BALL) begin                              // a sphere: |P + tD - C| = r
                qx = px - ox[k]; qy = py - oy[k]; qz = pz - oz[k];
                aa = a + dz * dz;
                b = qx * dx + qy * dy + qz * dz;
                c0 = qx * qx + qy * qy + qz * qz - orad[k] * orad[k];
                if (c0 <= 0.0) continue;                             // the lens is inside it
                disc = b * b - aa * c0;
                if (disc < 0.0) continue;
                t = (-b - $sqrt(disc)) / aa;
                if (t <= 0.0 || t >= t_best) continue;
                t_best = t; hit = k; top = 0;
                continue;
            end
            if (a < 1.0e-12) continue;
            qx = px - ox[k]; qy = py - oy[k];
            b = qx * dx + qy * dy;
            c0 = qx * qx + qy * qy - orad[k] * orad[k];
            if (c0 <= 0.0) continue;                                 // the lens is inside it (reported elsewhere)
            disc = b * b - a * c0;
            if (disc < 0.0) continue;
            t = (-b - $sqrt(disc)) / a;                              // the near side
            if (t <= 0.0 || t >= t_best) continue;
            z = pz + t * dz;
            if (z >= 0.0 && z <= oht[k]) begin t_best = t; hit = k; top = 0; end
            else if (z > oht[k] && pz > oht[k] && dz < 0.0) begin    // looking down onto its top
                tt = (oht[k] - pz) / dz;
                hx = px + tt * dx - ox[k]; hy = py + tt * dy - oy[k];
                if (tt > 0.0 && tt < t_best && hx * hx + hy * hy <= orad[k] * orad[k]) begin t_best = tt; hit = k; top = 1; end
            end
        end
        if (tfl[i] > 0.0 && tfl[i] < t_best)                         // the floor is nearer than any object
            return floor_at(px + tfl[i] * dx, py + tfl[i] * dy, dfl[i]);
        if (hit >= 0 && okind[hit] == BLOCK) begin                  // a flat face: brighter where it faces the camera
            if (face == 3) return scale_rgb(orgb[hit], 1.05);        // the top
            if (face == -3) return scale_rgb(orgb[hit], 0.60);       // the underside (a card held up)
            // the face's outward normal (written out: Verilator does -(face / 2) * real as an unsigned division)
            if (face == 1) begin nx = bc[hit]; ny = bs[hit]; end
            else if (face == -1) begin nx = -bc[hit]; ny = -bs[hit]; end
            else if (face == 2) begin nx = -bs[hit]; ny = bc[hit]; end
            else begin nx = bs[hit]; ny = -bc[hit]; end
            shade = 0.70 + 0.30 * maxr(0.0, -(nx * dx + ny * dy) / $sqrt(a));
            if (face == -2 && bbars[hit] != "") begin                // a card's front (the -v face: v points behind it): its bars,
                                                                     // from the left as seen from the front
                nbar = bbars[hit].len();
                su = (px + t_best * dx - ox[hit]) * bc[hit] + (py + t_best * dy - oy[hit]) * bs[hit];
                ib = int'($floor((su + bhl[hit]) / (2.0 * bhl[hit]) * real'(nbar)));
                ib = (ib < 0) ? 0 : (ib >= nbar) ? nbar - 1 : ib;
                if (bbars[hit].getc(ib) == "1") return scale_rgb(bbar_rgb[hit], shade);
            end
            return scale_rgb(orgb[hit], shade);
        end
        if (hit >= 0) begin
            if (okind[hit] == BALL) begin                            // lit from above: bright on top, darker underneath
                nx = (px + t_best * dx - ox[hit]) / orad[hit]; ny = (py + t_best * dy - oy[hit]) / orad[hit];
                nz = (pz + t_best * dz - oz[hit]) / orad[hit];
                return scale_rgb(orgb[hit], 0.50 + 0.55 * maxr(0.0, nx * LX + ny * LY + nz * LZ));
            end
            if (top) return scale_rgb(orgb[hit], 1.05);
            hx = px + t_best * dx; hy = py + t_best * dy;
            nx = (hx - ox[hit]) / orad[hit]; ny = (hy - oy[hit]) / orad[hit];
            dxy = $sqrt(a);
            shade = 0.70 + 0.30 * maxr(0.0, -(nx * dx + ny * dy) / dxy);   // brighter where it faces the camera: looks round
            z = pz + t_best * dz;
            return scale_rgb((z >= oblo[hit] && z <= obhi[hit]) ? obrgb[hit] : orgb[hit], shade);
        end
        t = az0[i] + heading_deg;                                    // world azimuth, wrapped to 0 .. 360 degrees
        t = t - 360.0 * $floor(t / 360.0);
        return backdrop(t, el[i]);
    endfunction

    // The light line: a colour times gain and the tint (each channel / 255), rounded, at most 255.
    function automatic logic [23:0] lit(input logic [23:0] c);
        /*verilator no_inline_task*/
        int r = int'(real'(c[23:16]) * light_gain * real'(light_tint[23:16]) / 255.0);
        int g = int'(real'(c[15:8]) * light_gain * real'(light_tint[15:8]) / 255.0);
        int b = int'(real'(c[7:0]) * light_gain * real'(light_tint[7:0]) / 255.0);
        r = (r > 255) ? 255 : r; g = (g > 255) ? 255 : g; b = (b > 255) ? 255 : b;
        return {r[7:0], g[7:0], b[7:0]};
    endfunction

    // ---- the picture for one pose ------------------------------------------------------------------
    function automatic void render(input real x, input real y, input real heading);
        real c = $cos(heading), s = $sin(heading), px, py;
        if (!rays_ready) init_rays();
        px = x + cam_fwd * c; py = y + cam_fwd * s;
        for (int i = 0; i < N; i++)
            scene[i] = trace(i, px, py, cam_h, rf[i] * c - rl[i] * s, rf[i] * s + rl[i] * c, ru[i], heading / DEG);
        if (light_gain != 1.0 || light_tint != 24'hFFFFFF) for (int i = 0; i < N; i++) scene[i] = lit(scene[i]);
        frames++;
        if (VERBOSE) narrate(x, y, heading);
    endfunction

    // ---- where things are, analytically (not through the renderer) ---------------------------------
    // Bearing of object k's centre from the lens, degrees, positive = to the left; and its horizontal range.
    function automatic real bearing_deg(input int k, input real x, input real y, input real heading);
        /*verilator no_inline_task*/
        real px = x + cam_fwd * $cos(heading), py = y + cam_fwd * $sin(heading);
        return wrap_pi($atan2(oy[k] - py, ox[k] - px) - heading) / DEG;
    endfunction
    function automatic real range_m(input int k, input real x, input real y, input real heading);
        /*verilator no_inline_task*/
        real px = x + cam_fwd * $cos(heading), py = y + cam_fwd * $sin(heading);
        return $sqrt((ox[k] - px) * (ox[k] - px) + (oy[k] - py) * (oy[k] - py));
    endfunction
    // From the ultrasonic sensor to the object's surface, horizontally (m): what the sensor reads when it hears it.
    function automatic real sonar_gap_m(input int k, input real x, input real y, input real heading);
        /*verilator no_inline_task*/
        real sx = x + sonar_fwd * $cos(heading), sy = y + sonar_fwd * $sin(heading), pu, pv, cu, cv;
        if (okind[k] == BLOCK) begin
            pu = (sx - ox[k]) * bc[k] + (sy - oy[k]) * bs[k]; pv = -(sx - ox[k]) * bs[k] + (sy - oy[k]) * bc[k];
            cu = maxr(-bhl[k], minr(bhl[k], pu)); cv = maxr(-bhw[k], minr(bhw[k], pv));
            return $sqrt((pu - cu) * (pu - cu) + (pv - cv) * (pv - cv));
        end
        return $sqrt((ox[k] - sx) * (ox[k] - sx) + (oy[k] - sy) * (oy[k] - sy)) - orad[k];
    endfunction

    // The columns, in a picture w columns wide whose centre is on the lens axis, between which object k's
    // silhouette lies (continuous coordinates: column n spans n .. n+1), at the height of the lens.
    // The edges are the tangents from the lens to the circle. Returns 0 if the object is behind the lens.
    function automatic bit predict_columns(input int k, input real x, input real y, input real heading, input int w,
                                           output real left, output real right);
        /*verilator no_inline_task*/
        real d = range_m(k, x, y, heading), b = bearing_deg(k, x, y, heading) * DEG, half, fw, ph = cam_pitch * DEG;
        left = 0.0; right = 0.0;
        if (d <= orad[k]) return 0;
        half = $asin(orad[k] / d);
        if (absr(b) + half >= PI / 2.0) return 0;
        fw = (real'(w) / 2.0) / $tan(hfov_deg * DEG / 2.0);
        left  = real'(w) / 2.0 - fw * $tan(b + half) / $cos(ph);
        right = real'(w) / 2.0 - fw * $tan(b - half) / $cos(ph);
        return 1;
    endfunction

    // The row, in a picture h rows high, on which the floor at forward distance d (m, from the lens) appears.
    function automatic real floor_row(input real d, input int h);
        real fh = (real'(h) * 4.0 / 3.0 / 2.0) / $tan(hfov_deg * DEG / 2.0);  // a 4:3 picture, square pixels
        real e = $atan2(cam_h, d);                                           // angle below the horizon
        return real'(h) / 2.0 + fh * $tan(e - cam_pitch * DEG);
    endfunction

    // Is any of object k inside the 640 x 480 picture (both ways)? For the narration of balls, which can be under it.
    function automatic bit in_picture(input int k, input real x, input real y, input real heading);
        /*verilator no_inline_task*/
        real l, r, d, top, bot, half_v, ang;
        if (!predict_columns(k, x, y, heading, 640, l, r) || r <= 0.0 || l >= 640.0) return 0;
        d = range_m(k, x, y, heading);
        half_v = $atan(240.0 / (320.0 / $tan(hfov_deg * DEG / 2.0))) / DEG;          // the picture's vertical half-angle
        top = (okind[k] == BALL) ? oz[k] + orad[k] : oht[k];
        bot = (okind[k] == BALL) ? oz[k] - orad[k] : 0.0;
        ang = -cam_pitch;                                                           // the lens axis's elevation
        return $atan2(top - cam_h, d) / DEG > ang - half_v && $atan2(bot - cam_h, d) / DEG < ang + half_v;
    endfunction

    // ---- the ultrasonic sensor's view ---------------------------------------------------------------
    // Distance (mm) from the sensor to the nearest object whose outline reaches into the beam, or -1 if
    // there is none within SONAR_MAX_M. A cylinder counts when the bearing to its centre is within the beam's
    // half-angle plus the angle the cylinder subtends; a ball when the angle between the beam's axis and the
    // direction to its centre (in three dimensions: the sensor is sonar_h up) is; the distance is to the
    // nearest point. An object with its echo off (echo=0 in the world file) is not heard.
    // range_mm(port, ...) is the same for the sensor on port 1, 2 or 3, wherever its sonar line puts it (-1: no sensor
    // on that port). Walls, boxes and cards: the nearest point of each that a ray of the beam meets, rays 1 degree apart
    // across the beam, in the plan (a sensor hears a wall at any angle here: a real one can miss a wall it meets at a
    // shallow angle).
    function automatic int range_ahead_mm(input real x, input real y, input real heading);
        return reading_mm(1, x, y, heading);
    endfunction
    // What sensor k reads: range_mm(), then its noise (each reading off by up to +-noise_mm, uniform) and its dropouts
    // (with probability dropout, no echo); without noise_mm and dropout, range_mm() exactly.
    function automatic int reading_mm(input int k, input real x, input real y, input real heading);
        /*verilator no_inline_task*/
        int r = range_mm(k, x, y, heading);
        real u;
        if (r < 0 || (sp_noise[k] == 0.0 && sp_drop[k] == 0.0)) return r;
        noise_n++;
        u = real'({32'd0, mix32(mix32(seed ^ 32'h51ED270B) ^ (noise_n * 32'h9E3779B9) ^ 32'(k))}) / 4294967296.0;
        if (u < sp_drop[k]) return -1;
        u = real'({32'd0, mix32(mix32(seed ^ 32'hA54FF53A) ^ (noise_n * 32'h85EBCA6B) ^ 32'(k))}) / 4294967296.0;
        r = r + int'(sp_noise[k] * (2.0 * u - 1.0));
        return (r < 20) ? 20 : r;                               // the sensor reads 2 cm at the least
    endfunction
    function automatic int range_mm(input int port, input real x, input real y, input real heading);
        /*verilator no_inline_task*/
        real fwd, left, half, hgt, ax, sx, sy, d, b, best = 1.0e9, dz, ca;
        real qx, qy, pu, pv, du, dv, t0, t1, ta, tb, tt, ang, tu, cinc;
        int  nr;
        if (!has_sonar(port)) return -1;
        cinc = $cos(sp_inc[port] * DEG);                                   // a flat face: heard within sp_inc of square on
        if (port == 1) begin fwd = sonar_fwd; half = sonar_half; hgt = sonar_h; end
        else begin fwd = sp_fwd[port]; half = sp_half[port]; hgt = sp_h[port]; end
        left = sp_left[port]; ax = heading + sp_ang[port] * DEG;
        sx = x + fwd * $cos(heading) - left * $sin(heading); sy = y + fwd * $sin(heading) + left * $cos(heading);
        foreach (ox[k]) begin
            if (!oecho[k] || okind[k] == BLOCK || ohide[k]) continue;
            if (okind[k] == BALL) begin
                dz = oz[k] - hgt;
                d = $sqrt((ox[k] - sx) * (ox[k] - sx) + (oy[k] - sy) * (oy[k] - sy) + dz * dz);
                if (d <= orad[k]) return 0;
                ca = ((ox[k] - sx) * $cos(ax) + (oy[k] - sy) * $sin(ax)) / d;
                ca = maxr(-1.0, minr(1.0, ca));
                if ($acos(ca) <= half * DEG + $asin(orad[k] / d)) best = minr(best, d - orad[k]);
                continue;
            end
            d = $sqrt((ox[k] - sx) * (ox[k] - sx) + (oy[k] - sy) * (oy[k] - sy));
            if (d <= orad[k]) return 0;
            b = wrap_pi($atan2(oy[k] - sy, ox[k] - sx) - ax);
            if (absr(b) <= half * DEG + $asin(orad[k] / d)) best = minr(best, d - orad[k]);
        end
        if (n_blocks > 0) begin
            nr = int'($ceil(2.0 * half - 1.0e-9)); if (nr < 1) nr = 1;
            foreach (ox[k]) if (okind[k] == BLOCK && oecho[k] && !ohide[k]) begin
                qx = sx - ox[k]; qy = sy - oy[k];
                pu = qx * bc[k] + qy * bs[k]; pv = -qx * bs[k] + qy * bc[k];
                if (absr(pu) <= bhl[k] && absr(pv) <= bhw[k]) return 0;      // the sensor is inside it
                if (bhl[k] + bhw[k] + SONAR_MAX_M < $sqrt(qx * qx + qy * qy) - 0.0) continue;   // too far away to hear
                for (int j = 0; j <= nr; j++) begin
                    ang = ax + (-half + 2.0 * half * real'(j) / real'(nr)) * DEG;
                    du = $cos(ang) * bc[k] + $sin(ang) * bs[k]; dv = -$cos(ang) * bs[k] + $sin(ang) * bc[k];
                    t0 = -1.0e30; t1 = 1.0e30;
                    if (absr(du) < 1.0e-12) begin if (absr(pu) > bhl[k]) continue; end
                    else begin ta = (-bhl[k] - pu) / du; tb = (bhl[k] - pu) / du; if (ta > tb) begin tt = ta; ta = tb; tb = tt; end
                               t0 = maxr(t0, ta); t1 = minr(t1, tb); end
                    tu = t0;                                                // where it enters across the ends (-1e30: never)
                    if (absr(dv) < 1.0e-12) begin if (absr(pv) > bhw[k]) continue; end
                    else begin ta = (-bhw[k] - pv) / dv; tb = (bhw[k] - pv) / dv; if (ta > tb) begin tt = ta; ta = tb; tb = tt; end
                               t0 = maxr(t0, ta); t1 = minr(t1, tb); end
                    if (t1 >= t0 && t0 > 0.0 && ((tu >= t0) ? absr(du) : absr(dv)) >= cinc - 1.0e-12) best = minr(best, t0);
                end
            end
        end
        return (best > SONAR_MAX_M) ? -1 : int'(best * 1000.0);
    endfunction

    // ---- things that move, and the robot touching them ---------------------------------------------------
    // step() is called by the bench every millisecond or so with the robot's pose. It moves the balls and
    // the walkers on to now, in steps of at most 1 ms, then checks the robot's outline against every object.

    function automatic void move_ball(input int k, input real h, input real t_end);
        /*verilator no_inline_task*/
        real sp, ns;
        if (oheld[k]) begin
            if (t_end < ostart[k]) return;
            oheld[k] = 0; ovx[k] = olvx[k]; ovy[k] = olvy[k]; ovz[k] = olvz[k];
            h = minr(h, t_end - ostart[k]);                       // it moves only for the part of this step after its release
            if (VERBOSE) $display("%s \"%s\" is %s: %0.2f m/s towards %0.1f deg%s", stamp(), oname[k],
                                  sel(olvz[k] > 0.0 || oz[k] > orad[k] + 1.0e-6, "thrown", "rolled"),
                                  $sqrt(ovx[k] * ovx[k] + ovy[k] * ovy[k]), $atan2(ovy[k], ovx[k]) / DEG,
                                  sel(olvz[k] != 0.0, $sformatf(", %0.2f m/s up", olvz[k]), ""));
        end
        if (oz[k] > orad[k] + 1.0e-9 || ovz[k] > 0.0) begin      // in the air: gravity, then the bounce
            ovz[k] -= GRAVITY_MPS2 * h;
            ox[k] += ovx[k] * h; oy[k] += ovy[k] * h; oz[k] += ovz[k] * h;
            if (oz[k] <= orad[k]) begin
                oz[k] = orad[k];
                if (ovz[k] < 0.0) begin
                    obounce[k]++;
                    if (VERBOSE && obounce[k] <= 3)
                        $display("%s \"%s\" bounces at (%0.2f, %0.2f) m, landing at %0.2f m/s%s", stamp(), oname[k], ox[k], oy[k], -ovz[k],
                                 sel(obounce[k] == 3, " (further bounces are not reported)", ""));
                    ovz[k] = -orest[k] * ovz[k];
                    if (ovz[k] < 0.15) ovz[k] = 0.0;                 // too little to leave the floor: it rolls from here
                end
            end
        end else begin                                           // rolling: slowing at a constant rate
            sp = $sqrt(ovx[k] * ovx[k] + ovy[k] * ovy[k]);
            if (sp > 0.0) begin
                ns = maxr(0.0, sp - odecel[k] * h);
                ox[k] += ovx[k] * (sp + ns) / (2.0 * sp) * h; oy[k] += ovy[k] * (sp + ns) / (2.0 * sp) * h;
                ovx[k] = ovx[k] * ns / sp; ovy[k] = ovy[k] * ns / sp;
                if (ns == 0.0 && VERBOSE) $display("%s \"%s\" has rolled to a stop at (%0.2f, %0.2f) m", stamp(), oname[k], ox[k], oy[k]);
            end
        end
    endfunction

    function automatic void move_walker(input int k, input real h, input real t_end);
        /*verilator no_inline_task*/
        real tx, ty, d, s;
        ovx[k] = 0.0; ovy[k] = 0.0;
        if (oheld[k]) begin
            if (t_end < ostart[k]) return;
            oheld[k] = 0;
            if (VERBOSE) $display("%s \"%s\" sets off at %0.2f m/s", stamp(), oname[k], wspeed[k]);
            h = minr(h, t_end - ostart[k]);
            if (h <= 0.0) return;
        end
        if (wwait[k] > 0.0) begin wwait[k] -= h; return; end
        if (wnext[k] >= wcount[k]) begin
            if (!wloop[k] || wcount[k] == 0) return;
            wnext[k] = 0;
        end
        tx = wpx[wfirst[k] + wnext[k]]; ty = wpy[wfirst[k] + wnext[k]];
        d = $sqrt((tx - ox[k]) * (tx - ox[k]) + (ty - oy[k]) * (ty - oy[k]));
        s = wspeed[k] * h;
        if (d <= s) begin                                        // there: on to the next, after the pause
            ovx[k] = (tx - ox[k]) / h; ovy[k] = (ty - oy[k]) / h;
            ox[k] = tx; oy[k] = ty; wnext[k]++; wwait[k] = wpause[k];
            if (VERBOSE) $display("%s \"%s\" reaches waypoint %0d (%0.2f, %0.2f) m%s", stamp(), oname[k], wnext[k], tx, ty,
                                  sel(wnext[k] >= wcount[k] && !wloop[k], " and stops there", ""));
        end else begin
            ovx[k] = (tx - ox[k]) / d * wspeed[k]; ovy[k] = (ty - oy[k]) / d * wspeed[k];
            ox[k] += ovx[k] * h; oy[k] += ovy[k] * h;
        end
    endfunction

    // A ball against a cylinder (a post, a walker's legs): it bounces off with its restitution.
    function automatic void ball_vs_cylinders(input int b);
        /*verilator no_inline_task*/
        real dx, dy, d, nx, ny, vn;
        foreach (ox[c]) begin
            if (okind[c] != CYL || ohide[c] || oz[b] - orad[b] > oht[c]) continue;
            dx = ox[b] - ox[c]; dy = oy[b] - oy[c]; d = $sqrt(dx * dx + dy * dy);
            if (d >= orad[b] + orad[c] || d < 1.0e-9) continue;
            nx = dx / d; ny = dy / d;
            vn = (ovx[b] - ovx[c]) * nx + (ovy[b] - ovy[c]) * ny;
            if (vn < 0.0) begin
                ovx[b] -= (1.0 + orest[b]) * vn * nx; ovy[b] -= (1.0 + orest[b]) * vn * ny;
                n_ball_hits_object++;
                if (VERBOSE) $display("%s \"%s\" bounces off \"%s\" at %0.2f m/s", stamp(), oname[b], oname[c], -vn);
            end
            ox[b] = ox[c] + nx * (orad[b] + orad[c] + 1.0e-4); oy[b] = oy[c] + ny * (orad[b] + orad[c] + 1.0e-4);
        end
    endfunction

    // A ball against a wall, a box or a card: it bounces off the nearest face with its restitution.
    function automatic void ball_vs_blocks(input int b);
        /*verilator no_inline_task*/
        real qx, qy, pu, pv, cu, cv, du, dv, d, nu, nv, nx, ny, vn, r;
        foreach (ox[c]) begin
            if (okind[c] != BLOCK || ohide[c] || oz[b] - orad[b] > oht[c] || oz[b] + orad[b] < bz0[c]) continue;
            qx = ox[b] - ox[c]; qy = oy[b] - oy[c];
            pu = qx * bc[c] + qy * bs[c]; pv = -qx * bs[c] + qy * bc[c];
            cu = maxr(-bhl[c], minr(bhl[c], pu)); cv = maxr(-bhw[c], minr(bhw[c], pv));
            du = pu - cu; dv = pv - cv; d = $sqrt(du * du + dv * dv);
            if (d >= orad[b]) continue;
            if (d > 1.0e-9) begin nu = du / d; nv = dv / d; end
            else if (bhl[c] - absr(pu) < bhw[c] - absr(pv)) begin nu = (pu >= 0.0) ? 1.0 : -1.0; nv = 0.0; cu = nu * bhl[c]; end
            else begin nu = 0.0; nv = (pv >= 0.0) ? 1.0 : -1.0; cv = nv * bhw[c]; end
            nx = nu * bc[c] - nv * bs[c]; ny = nu * bs[c] + nv * bc[c];
            vn = ovx[b] * nx + ovy[b] * ny;
            if (vn < 0.0) begin
                ovx[b] -= (1.0 + orest[b]) * vn * nx; ovy[b] -= (1.0 + orest[b]) * vn * ny;
                n_ball_hits_object++;
                if (VERBOSE) $display("%s \"%s\" bounces off the %s \"%s\" at %0.2f m/s", stamp(), oname[b], bsub[c], oname[c], -vn);
            end
            r = orad[b] + 1.0e-4;
            ox[b] = ox[c] + (cu + nu * r) * bc[c] - (cv + nv * r) * bs[c];
            oy[b] = oy[c] + (cu + nu * r) * bs[c] + (cv + nv * r) * bc[c];
        end
    endfunction

    // The robot's outline against a block (both rectangles, by their separating axes): touching? Then which side of
    // the robot, and the robot's speed into it there.
    function automatic bit robot_vs_block(input int k, input real x, input real y, input real heading, output string side,
                                          output real speed);
        /*verilator no_inline_task*/
        real c = $cos(heading), s = $sin(heading), rx, ry, ax[4], ay[4], nx, ny, ra, rb, gap, pu, pv, cu, cv, wx, wy, lf, ll, n, vpx, vpy;
        real hl = rob_len / 2.0, hw = rob_wid / 2.0;
        side = ""; speed = 0.0;
        if (bz0[k] >= rob_ht) return 0;                                 // held up above the robot
        rx = x + rob_ctr * c; ry = y + rob_ctr * s;                      // the outline's centre
        ax[0] = c; ay[0] = s; ax[1] = -s; ay[1] = c; ax[2] = bc[k]; ay[2] = bs[k]; ax[3] = -bs[k]; ay[3] = bc[k];
        for (int i = 0; i < 4; i++) begin
            nx = ax[i]; ny = ay[i];
            ra = hl * absr(c * nx + s * ny) + hw * absr(-s * nx + c * ny);
            rb = bhl[k] * absr(bc[k] * nx + bs[k] * ny) + bhw[k] * absr(-bs[k] * nx + bc[k] * ny);
            gap = absr((ox[k] - rx) * nx + (oy[k] - ry) * ny);
            if (gap > ra + rb) return 0;                                 // an axis that separates them
        end
        pu = (rx - ox[k]) * bc[k] + (ry - oy[k]) * bs[k]; pv = -(rx - ox[k]) * bs[k] + (ry - oy[k]) * bc[k];
        cu = maxr(-bhl[k], minr(bhl[k], pu)); cv = maxr(-bhw[k], minr(bhw[k], pv));
        wx = ox[k] + cu * bc[k] - cv * bs[k]; wy = oy[k] + cu * bs[k] + cv * bc[k];     // the block's point nearest the outline's centre
        lf = (wx - rx) * c + (wy - ry) * s; ll = -(wx - rx) * s + (wy - ry) * c;
        side = (absr(lf) / hl >= absr(ll) / hw) ? sel(lf > 0.0, "front", "back") : sel(ll > 0.0, "left side", "right side");
        n = $sqrt((wx - rx) * (wx - rx) + (wy - ry) * (wy - ry));
        vpx = rob_vx - rob_w * (wy - y); vpy = rob_vy + rob_w * (wx - x);
        if (n > 1.0e-9) speed = maxr(0.0, (vpx * (wx - rx) + vpy * (wy - ry)) / n);
        return 1;
    endfunction

    // The robot's outline against every object. The outline is a rectangle around (rob_ctr ahead of) the turning
    // centre; an object touches it when its outline on the floor comes within its radius of the rectangle (a ball only
    // while it is lower than the robot is tall).
    function automatic void robot_contacts(input real x, input real y, input real heading);
        /*verilator no_inline_task*/
        real c = $cos(heading), s = $sin(heading), qx, qy, lf, ll, cf, cl, df, dl, d, nf, nl, nwx, nwy, cpx, cpy, vpx, vpy, rvn, sp;
        real hl = rob_len / 2.0, hw = rob_wid / 2.0;
        string side;
        foreach (ox[k]) begin
            if (ocapt[k] || ohide[k]) begin otouch[k] = 0; continue; end   // caught (carried) or hidden: not touched
            if (okind[k] == BLOCK) begin
                if (!robot_vs_block(k, x, y, heading, side, sp)) begin otouch[k] = 0; continue; end
                if (!otouch[k]) begin
                    ev_t.push_back(now_s()); ev_k.push_back(k); ev_speed.push_back(sp); ev_side.push_back(side);
                    $display("%s CRASH: the robot's %s runs into the %s \"%s\" at %0.2f m/s (the chassis model does not stop it: it drives on through)",
                             stamp(), side, bsub[k], oname[k], sp);
                end
                otouch[k] = 1;
                continue;
            end
            if (okind[k] == BALL && oz[k] - orad[k] >= rob_ht) begin otouch[k] = 0; continue; end   // flying over
            if (okind[k] == BALL && bin_len > 0.0 && oz[k] > bin_rim() && over_bin(k, x, y, heading)) begin otouch[k] = 0; continue; end   // into the bin
            qx = ox[k] - x; qy = oy[k] - y;
            lf = qx * c + qy * s - rob_ctr; ll = -qx * s + qy * c;            // in the robot's frame: forward, left
            cf = maxr(-hl, minr(hl, lf)); cl = maxr(-hw, minr(hw, ll));
            df = lf - cf; dl = ll - cl; d = $sqrt(df * df + dl * dl);
            if (d >= orad[k]) begin otouch[k] = 0; continue; end
            if (d > 1.0e-9) begin nf = df / d; nl = dl / d; end
            else if (hl - absr(lf) < hw - absr(ll)) begin nf = (lf >= 0.0) ? 1.0 : -1.0; nl = 0.0; cf = nf * hl; end   // its centre is
            else begin nf = 0.0; nl = (ll >= 0.0) ? 1.0 : -1.0; cl = nl * hw; end                                       // inside: nearest side
            side = sel(absr(nf) >= absr(nl), sel(nf > 0.0, "front", "back"), sel(nl > 0.0, "left side", "right side"));
            nwx = nf * c - nl * s; nwy = nf * s + nl * c;                      // the normal, robot to object, in the world
            cpx = (cf + rob_ctr) * c - cl * s; cpy = (cf + rob_ctr) * s + cl * c;   // the touching point, from the turning centre
            vpx = rob_vx - rob_w * cpy; vpy = rob_vy + rob_w * cpx;            // and its velocity
            rvn = (ovx[k] - vpx) * nwx + (ovy[k] - vpy) * nwy;                  // the object's speed away from the robot there
            sp = -rvn;
            if (okind[k] == BALL) begin                                         // it bounces off the robot, which is far heavier
                if (rvn < 0.0) begin ovx[k] -= (1.0 + orest[k]) * rvn * nwx; ovy[k] -= (1.0 + orest[k]) * rvn * nwy; end
                ox[k] = x + cpx + nwx * (orad[k] + 1.0e-4); oy[k] = y + cpy + nwy * (orad[k] + 1.0e-4);
            end
            if (!otouch[k]) begin
                ev_t.push_back(now_s()); ev_k.push_back(k); ev_speed.push_back(maxr(0.0, sp)); ev_side.push_back(side);
                if (okind[k] == BALL)
                    $display("%s CONTACT: the robot's %s hits \"%s\" at %0.2f m/s; the ball now goes %0.2f m/s towards %0.0f deg",
                             stamp(), side, oname[k], maxr(0.0, sp), $sqrt(ovx[k] * ovx[k] + ovy[k] * ovy[k]), $atan2(ovy[k], ovx[k]) / DEG);
                else
                    $display("%s CRASH: the robot's %s runs into %s\"%s\" at %0.2f m/s (the chassis model does not stop it: it drives on through)",
                             stamp(), side, sel(is_walker(k), "the walker ", ""), oname[k], maxr(0.0, sp));
            end
            otouch[k] = 1;
        end
    endfunction

    function automatic void step(input real x, input real y, input real heading);
        real t = now_s(), dt, h, zb;
        int  n;
        if (t_step < 0.0) begin t_step = t; t_first = t; rx_prev = x; ry_prev = y; rh_prev = heading; return; end
        dt = t - t_step;
        if (dt <= 0.0) return;
        rob_vx = (x - rx_prev) / dt; rob_vy = (y - ry_prev) / dt; rob_w = (heading - rh_prev) / dt;
        n = int'($ceil(dt / 0.001 - 1.0e-9)); if (n < 1) n = 1;
        h = dt / real'(n);
        if (gname.size() > 0) begin gpx.delete(); gpy.delete(); foreach (ox[k]) begin gpx.push_back(ox[k]); gpy.push_back(oy[k]); end end
        for (int i = 1; i <= n; i++)
            foreach (ox[k]) begin
                if (okind[k] == BALL) begin
                    if (!ocapt[k]) begin
                        zb = oz[k];
                        move_ball(k, h, t_step + h * real'(i));
                        if (bin_len > 0.0) into_bin(k, zb, x, y, heading);
                        if (!ocapt[k]) begin ball_vs_cylinders(k); if (n_blocks > 0) ball_vs_blocks(k); end
                    end
                end
                else if (is_walker(k)) move_walker(k, h, t_step + h * real'(i));
            end
        if (cap_depth > 0.0 || bin_len > 0.0) capture_and_carry(x, y, heading);
        robot_contacts(x, y, heading);
        if (gname.size() > 0) begin
            foreach (ox[k]) if (okind[k] != BLOCK && (gpx[k] != ox[k] || gpy[k] != oy[k])) gate_cross(k, gpx[k], gpy[k], ox[k], oy[k]);
            gate_cross(-1, rx_prev, ry_prev, x, y);
        end
        if (evt_act.size() > 0) run_events(x, y, heading);
        t_step = t; rx_prev = x; ry_prev = y; rh_prev = heading;
    endfunction

    // For a mission's checks: touches of object k (k = -1: of anything), the first one's time (-1: none), crashes
    // (touches of cylinders and walkers: things a robot must not run into).
    function automatic int contacts_with(input int k);
        int n = 0;
        foreach (ev_k[i]) if (k < 0 || ev_k[i] == k) n++;
        return n;
    endfunction
    function automatic real first_contact_s(input int k);
        foreach (ev_k[i]) if (k < 0 || ev_k[i] == k) return ev_t[i];
        return -1.0;
    endfunction
    function automatic int crashes();
        int n = 0;
        foreach (ev_k[i]) if (okind[ev_k[i]] == CYL || okind[ev_k[i]] == BLOCK) n++;
        return n;
    endfunction
    function automatic void print_events();
        /*verilator no_inline_task*/
        $display("%s %0d contact(s) between the robot and the world%s", stamp(), ev_k.size(), sel(ev_k.size() > 0, ":", ""));
        foreach (ev_k[i]) $display("%s   at %0.3f s the robot's %s touched %s \"%s\" at %0.2f m/s", stamp(), ev_t[i], ev_side[i],
                                   sel(okind[ev_k[i]] == BALL, "the ball", sel(okind[ev_k[i]] == BLOCK, {"the ", bsub[ev_k[i]]},
                                                                               sel(is_walker(ev_k[i]), "the walker", "the cylinder"))),
                                   oname[ev_k[i]], ev_speed[i]);
    endfunction


    // ==================================================================================================
    //  The capture zone, gates, events and the expect lines (the mission written in the world file)
    // ==================================================================================================
    // Does name match pattern (* any run of characters, ? any one)?
    function automatic bit glob(input string p, input string s);
        /*verilator no_inline_task*/
        int i = 0, j = 0, star = -1, mark = 0;
        while (j < s.len()) begin
            if (i < p.len() && (p.getc(i) == "?" || p.getc(i) == s.getc(j))) begin i++; j++; end
            else if (i < p.len() && p.getc(i) == "*") begin star = i; mark = j; i++; end
            else if (star >= 0) begin i = star + 1; mark++; j = mark; end
            else return 0;
        end
        while (i < p.len() && p.getc(i) == "*") i++;
        return i == p.len();
    endfunction

    // The distance (m) from the robot's outline (a rectangle) to thing k's outline; 0 when they touch.
    function automatic real point_rect(input real px, input real py, input real cx, input real cy, input real c, input real s,
                                       input real hl, input real hw);
        real u = (px - cx) * c + (py - cy) * s, v = -(px - cx) * s + (py - cy) * c, du, dv;
        du = maxr(0.0, absr(u) - hl); dv = maxr(0.0, absr(v) - hw);
        return $sqrt(du * du + dv * dv);
    endfunction
    function automatic real robot_gap(input int k, input real x, input real y, input real heading);
        /*verilator no_inline_task*/
        real c = $cos(heading), s = $sin(heading), rx, ry, hl = rob_len / 2.0, hw = rob_wid / 2.0, best = 1.0e9, cx, cy, ax, ay;
        string side; real sp;
        rx = x + rob_ctr * c; ry = y + rob_ctr * s;
        if (okind[k] != BLOCK) return maxr(0.0, point_rect(ox[k], oy[k], rx, ry, c, s, hl, hw) - orad[k]);
        if (robot_vs_block(k, x, y, heading, side, sp)) return 0.0;
        for (int a = -1; a <= 1; a += 2) for (int b = -1; b <= 1; b += 2) begin     // the corners of each, to the other
            cx = rx + a * hl * c - b * hw * s; cy = ry + a * hl * s + b * hw * c;
            best = minr(best, point_rect(cx, cy, ox[k], oy[k], bc[k], bs[k], bhl[k], bhw[k]));
            ax = ox[k] + a * bhl[k] * bc[k] - b * bhw[k] * bs[k]; ay = oy[k] + a * bhl[k] * bs[k] + b * bhw[k] * bc[k];
            best = minr(best, point_rect(ax, ay, rx, ry, c, s, hl, hw));
        end
        return best;
    endfunction

    // Is the robot at place or thing `name`: inside a bay or patch (its turning centre), or within within_m of a thing?
    function automatic bit robot_at(input string name, input real within_m, input real x, input real y, input real heading);
        /*verilator no_inline_task*/
        int k;
        foreach (plname[p]) if (plname[p] == name) begin
            if (pldisc[p]) return (x - plx[p]) * (x - plx[p]) + (y - ply[p]) * (y - ply[p]) <= plhl[p] * plhl[p];
            return point_rect(x, y, plx[p], ply[p], plc[p], pls[p], plhl[p], plhw[p]) == 0.0;
        end
        k = find(name);
        return k >= 0 && robot_gap(k, x, y, heading) <= within_m;
    endfunction

    // The capture zone: catch the balls that come into it; carry the ones caught.
    function automatic void capture_and_carry(input real x, input real y, input real heading);
        /*verilator no_inline_task*/
        real c = $cos(heading), s = $sin(heading), lf, ll, f0 = rob_ctr + rob_len / 2.0;
        foreach (ox[k]) if (okind[k] == BALL) begin
            if (ocapt[k]) begin                                  // caught: it stays where it was caught, on the robot
                ox[k] = x + ocf[k] * c - ocl[k] * s; oy[k] = y + ocf[k] * s + ocl[k] * c;
                ovx[k] = rob_vx; ovy[k] = rob_vy; ovz[k] = 0.0;
                continue;
            end
            if (oz[k] - orad[k] >= rob_ht) continue;              // flying over
            lf = (ox[k] - x) * c + (oy[k] - y) * s; ll = -(ox[k] - x) * s + (oy[k] - y) * c;
            if (cap_depth > 0.0 && lf >= f0 && lf <= f0 + cap_depth && absr(ll) <= cap_width / 2.0) begin
                ocapt[k] = 1; ocf[k] = lf; ocl[k] = ll; ocap_t[k] = now_s(); n_capt++;
                oheld[k] = 0; ovz[k] = 0.0; oz[k] = orad[k];
                $display("%s CAPTURED: ball \"%s\" at %0.3f s (%0d caught so far)", stamp(), oname[k], now_s(), n_capt);
            end
        end
    endfunction
    // The bin: its rim's height, whether a ball's centre is over its opening, and a ball coming down into it.
    function automatic real bin_rim(); return (bin_h > 0.0) ? bin_h : rob_ht; endfunction
    function automatic real bin_ctr(); return (bin_fwd > -1.0e8) ? bin_fwd : rob_ctr; endfunction
    function automatic bit over_bin(input int k, input real x, input real y, input real heading);
        real lf, ll;
        lf = (ox[k] - x) * $cos(heading) + (oy[k] - y) * $sin(heading) - bin_ctr();
        ll = -(ox[k] - x) * $sin(heading) + (oy[k] - y) * $cos(heading);
        return absr(lf) <= bin_len / 2.0 && absr(ll) <= bin_wid / 2.0;
    endfunction
    function automatic void into_bin(input int k, input real z_before, input real x, input real y, input real heading);
        /*verilator no_inline_task*/
        real c = $cos(heading), s = $sin(heading);
        if (!(z_before > bin_rim() && oz[k] <= bin_rim() && ovz[k] < 0.0 && over_bin(k, x, y, heading))) return;
        ocapt[k] = 1; ocf[k] = (ox[k] - x) * c + (oy[k] - y) * s; ocl[k] = -(ox[k] - x) * s + (oy[k] - y) * c;
        ocap_t[k] = now_s(); n_capt++; ohide[k] = 1; oheld[k] = 0; ovz[k] = 0.0; oz[k] = bin_rim();
        $display("%s CAPTURED: ball \"%s\" at %0.3f s, into the bin (%0d caught so far)", stamp(), oname[k], now_s(), n_capt);
    endfunction
    function automatic bit captured(input int k); return k >= 0 && k < ocapt.size() && ocapt[k]; endfunction
    function automatic int n_captured(); return n_capt; endfunction

    // A thing (k >= 0) or the robot (k = -1) moving from (ax, ay) to (bx, by): does it cross a gate? (recorded)
    function automatic void gate_cross(input int k, input real ax, input real ay, input real bx, input real by);
        /*verilator no_inline_task*/
        real d1, d2, d3, d4;
        foreach (gname[g]) begin
            d1 = (gx1[g] - gx0[g]) * (ay - gy0[g]) - (gy1[g] - gy0[g]) * (ax - gx0[g]);
            d2 = (gx1[g] - gx0[g]) * (by - gy0[g]) - (gy1[g] - gy0[g]) * (bx - gx0[g]);
            d3 = (bx - ax) * (gy0[g] - ay) - (by - ay) * (gx0[g] - ax);
            d4 = (bx - ax) * (gy1[g] - ay) - (by - ay) * (gx1[g] - ax);
            if (((d1 < 0.0 && d2 >= 0.0) || (d1 >= 0.0 && d2 < 0.0)) && ((d3 < 0.0 && d4 >= 0.0) || (d3 >= 0.0 && d4 < 0.0))) begin
                cr_t.push_back(now_s()); cr_k.push_back(k); cr_g.push_back(g);
                $display("%s %s goes through the gate \"%s\"", stamp(), (k < 0) ? "the robot" : $sformatf("\"%s\"", oname[k]), gname[g]);
            end
        end
    endfunction

    // The event lines, every step: when one's moment comes, it happens (once).
    function automatic void run_events(input real x, input real y, input real heading);
        /*verilator no_inline_task*/
        bit go; real v; int k;
        foreach (evt_act[e]) if (!evt_done[e]) begin
            if (evt_at[e] >= 0.0) go = now_s() - t_first >= evt_at[e];     // at_s: from the world's first step (the run's start)
            else if (evt_near[e] != "") go = robot_at(evt_near[e], evt_within[e], x, y, heading);
            else begin
                v = (evt_var[e] == "robot_x_m") ? x : (evt_var[e] == "robot_y_m") ? y : heading / DEG;
                go = (evt_op[e] == ">") ? v > evt_val[e] : v < evt_val[e];
            end
            if (!go) continue;
            evt_done[e] = 1;
            evt_fire_t[e] = (evt_at[e] >= 0.0) ? t_first + evt_at[e] : now_s();
            k = find(evt_target[e]);
            if (evt_act[e] == "release" && k >= 0) begin ostart[k] = now_s(); oheld[k] = 1; end
            if (evt_act[e] == "show" || evt_act[e] == "hide") set_hidden(evt_target[e], evt_act[e] == "hide");
            $display("%s EVENT \"%s\" (world file line %0d): %s \"%s\"", stamp(), evt_name[e], evt_line[e], evt_act[e], evt_target[e]);
        end
    endfunction

    // Show or hide a thing or a patch, by name.
    function automatic void set_hidden(input string name, input bit h);
        foreach (ox[k]) if (oname[k] == name) ohide[k] = h;
        foreach (pname[q]) if (pname[q] == name) phide[q] = h;
    endfunction
    // A number in a line of JSON: "key":value (0 and no: not there).
    function automatic bit json_num(input string line, input string key, output real v);
        int p, q;
        v = 0.0;
        p = str_find(line, {"\"", key, "\":"});
        if (p < 0) return 0;
        p = p + key.len() + 3;
        while (p < line.len() && line.getc(p) == " ") p++;
        q = p;
        while (q < line.len() && (is_digit(line.getc(q)) || line.getc(q) == "-" || line.getc(q) == "." || line.getc(q) == "e" || line.getc(q) == "E" || line.getc(q) == "+")) q++;
        if (q == p) return 0;
        v = line.substr(p, q - 1).atoreal();
        return 1;
    endfunction
    // The bench hands over every line the design sends the chassis (GPIO_1[31]) with the time of its first byte. A
    // change of command (its T, L and R) is the design's reaction to every event that has happened and has none yet.
    function automatic void command_line(input string line, input real t0);
        /*verilator no_inline_task*/
        real tv, lv, rv; string key;
        if (!json_num(line, "T", tv) || !json_num(line, "L", lv) || !json_num(line, "R", rv)) return;
        key = $sformatf("%0g %0g %0g", tv, lv, rv);
        if (key == last_cmd) return;
        last_cmd = key; n_cmd_changes++;
        foreach (evt_act[e]) if (evt_done[e] && evt_react[e] < 0.0 && t0 >= evt_fire_t[e]) begin
            evt_react[e] = t0 - evt_fire_t[e];
            $display("%s REACTION: the design changed its command %0.3f s after the event \"%s\" (the event at %0.3f s, the line's first byte at %0.3f s: %s)",
                     stamp(), evt_react[e], evt_name[e], evt_fire_t[e], t0, line);
        end
    endfunction
    function automatic int event_index(input string name);
        foreach (evt_name[q]) if (evt_name[q] == name) return q;
        return -1;
    endfunction

    // ---- expect: what the bench calls --------------------------------------------------------------------------
    // Every 10 ms: where the robot is and its wheels' speeds.
    function automatic void expect_tick(input real x, input real y, input real heading, input real vl, input real vr);
        /*verilator no_inline_task*/
        string names[$]; int k, n; real g;
        if (!ex_started) begin ex_started = 1; last_x = x; last_y = y; end
        moved_m += $sqrt((x - last_x) * (x - last_x) + (y - last_y) * (y - last_y)); last_x = x; last_y = y;
        if (absr(vl) < 0.005 && absr(vr) < 0.005) begin if (still_since < 0.0) still_since = now_s(); end
        else begin still_since = -1.0; ever_moved = 1; end
        foreach (ex_kind[e]) begin
            if (ex_kind[e] == "visit" || ex_kind[e] == "avoid") begin
                split_list(ex_list[e], names);
                foreach (names[j]) if (!ex_bit(e, j) && robot_at(names[j], ex_v1[e], x, y, heading)) begin
                    set_bit(e, j);
                    if (ex_kind[e] == "visit") begin
                        if (ex_flag[e] && j != ex_c2[e]) ex_m1[e] = 1.0;     // in_order, and not the next one
                        ex_c2[e]++;
                        $display("%s the robot is at \"%s\" (expect visit, %0d of %0d)", stamp(), names[j], ex_c2[e], names.size());
                    end else begin
                        if (ex_t1[e] < 0.0) begin ex_t1[e] = now_s(); ex_name[e] = names[j]; end
                        $display("%s the robot is at \"%s\", which it must avoid", stamp(), names[j]);
                    end
                end
            end
            if (ex_kind[e] == "follow") begin
                k = find(ex_name[e]);
                if (k >= 0 && !oheld[k]) begin
                    g = robot_gap(k, x, y, heading);
                    ex_c1[e]++; if (g >= ex_v1[e] && g <= ex_v2[e]) ex_c2[e]++;
                    ex_m1[e] = (ex_c1[e] == 1) ? g : ex_m1[e];
                    ex_t1[e] = (ex_c1[e] == 1) ? g : minr(ex_t1[e], g); ex_t2[e] = (ex_c1[e] == 1) ? g : maxr(ex_t2[e], g);
                end
            end
        end
    endfunction
    // A position the design reported (map_within_m), in metres.
    function automatic void expect_report(input real x, input real y);
        rep_x.push_back(x); rep_y.push_back(y); rep_t.push_back(now_s());
        $display("%s the design reports a find at (%0.3f, %0.3f) m", stamp(), x, y);
    endfunction
    // Has every goal been met (so the run can end early)? The robot must have stood still for 0.5 s too.
    function automatic bit expect_done(input real x, input real y, input real heading);
        /*verilator no_inline_task*/
        bit any = 0;
        foreach (ex_kind[e]) begin
            case (ex_kind[e])
                "stop":      begin any = 1; if (!(still_since >= 0.0 && now_s() - still_since >= 0.5 && moved_m > 0.01 &&
                                                  robot_gap(find(ex_name[e]), x, y, heading) <= ex_v1[e])) return 0; end
                "contact":   begin any = 1; if (contacts_with(find(ex_name[e])) == 0 || (ex_list[e] != "" && !crossed(find(ex_name[e]), ex_list[e]))) return 0; end
                "collected": begin any = 1; if (n_matching_captured(ex_name[e]) < ex_n[e]) return 0; end
                "react":     begin any = 1; if (event_index(ex_name[e]) < 0 || evt_react[event_index(ex_name[e])] < 0.0) return 0; end
                "visit":     begin any = 1; if (ex_c2[e] < list_size(ex_list[e])) return 0; end
                "follow", "map": return 0;
                default: ;
            endcase
        end
        return any && ever_moved && still_since >= 0.0 && now_s() - still_since >= 0.5;   // moved, then stood still
    endfunction
    // At the end: each expect's verdict, in exp_ok and exp_text.
    function automatic void expect_end(input real x, input real y, input real heading);
        /*verilator no_inline_task*/
        string names[$], s, first; int k, n, found; real g, d, best; bit ok;
        foreach (ex_kind[e]) begin
            case (ex_kind[e])
                "stop": begin
                    k = find(ex_name[e]); g = robot_gap(k, x, y, heading);
                    ok = still_since >= 0.0 && now_s() - still_since >= 0.5 && moved_m > 0.01 && g <= ex_v1[e] && g >= ex_v2[e] &&
                         (ex_v3[e] < 0.0 || still_since <= ex_v3[e]);
                    s = (still_since < 0.0 || now_s() - still_since < 0.5) ? $sformatf("the robot was still moving at the end, %0.3f m from \"%s\"", g, ex_name[e])
                      : (moved_m <= 0.01) ? "the robot never moved"
                      : $sformatf("the robot stopped %0.3f m from \"%s\" at %0.2f s", g, ex_name[e], still_since);
                    s = {s, $sformatf(" (expect stop_within_m=%0.3f%s%s)", ex_v1[e], sel(ex_v2[e] > 0.0, $sformatf(", at least %0.3f m", ex_v2[e]), ""),
                                      sel(ex_v3[e] >= 0.0, $sformatf(", by %0.1f s", ex_v3[e]), ""))};
                end
                "never_touch": begin
                    n = 0; first = "";
                    foreach (ev_k[i]) if (glob(ex_name[e], oname[ev_k[i]])) begin n++; if (first == "") first = $sformatf(", first \"%s\" at %0.2f s", oname[ev_k[i]], ev_t[i]); end
                    ok = n == 0;
                    s = ok ? $sformatf("the robot touched nothing called %s (expect never_touch)", ex_name[e])
                           : $sformatf("the robot touched %0d thing(s) called %s%s (expect never_touch)", n, ex_name[e], first);
                end
                "visit": begin
                    split_list(ex_list[e], names);
                    ok = ex_c2[e] == names.size() && ex_m1[e] == 0.0;
                    s = $sformatf("the robot went to %0d of %0d places (%s)%s (expect visit)", ex_c2[e], names.size(), ex_list[e],
                                  sel(ex_m1[e] != 0.0, ", but not in the order given", ""));
                end
                "avoid": begin
                    ok = ex_t1[e] < 0.0;
                    s = ok ? $sformatf("the robot kept away from %s (expect avoid)", ex_list[e])
                           : $sformatf("the robot went to \"%s\", which it must avoid, at %0.2f s (expect avoid)", ex_name[e], ex_t1[e]);
                end
                "contact": begin
                    k = find(ex_name[e]); n = contacts_with(k);
                    ok = n > 0 && (ex_list[e] == "" || crossed(k, ex_list[e]));
                    s = $sformatf("the robot %s \"%s\"%s%s (expect contact)", (n > 0) ? $sformatf("touched") : "never touched", ex_name[e],
                                  (n > 0) ? $sformatf(" at %0.2f s", first_contact_s(k)) : "",
                                  (ex_list[e] == "") ? "" : crossed(k, ex_list[e]) ? $sformatf(", and it went through the gate \"%s\"", ex_list[e])
                                                                                   : $sformatf(", but it did not go through the gate \"%s\"", ex_list[e]));
                end
                "react": begin
                    k = event_index(ex_name[e]);
                    ok = k >= 0 && evt_done[k] && evt_react[k] >= 0.0 && evt_react[k] <= ex_v1[e];
                    if (k < 0 || !evt_done[k]) s = $sformatf("the event \"%s\" never happened (expect react_within_s)", ex_name[e]);
                    else if (evt_react[k] < 0.0)
                        s = $sformatf("the design never changed its command after the event \"%s\" at %0.3f s (expect react_within_s=%0.3f)", ex_name[e], evt_fire_t[k], ex_v1[e]);
                    else s = $sformatf("the design changed its command %0.3f s after the event \"%s\" (expect react_within_s=%0.3f)", evt_react[k], ex_name[e], ex_v1[e]);
                end
                "collected": begin
                    n = n_matching_captured(ex_name[e]);
                    ok = n >= ex_n[e];
                    s = $sformatf("%0d ball(s) called %s collected, of %0d wanted (expect collected)", n, ex_name[e], ex_n[e]);
                end
                "follow": begin
                    ok = ex_c1[e] > 0 && 100.0 * real'(ex_c2[e]) / real'(ex_c1[e]) >= ex_v3[e];
                    s = (ex_c1[e] == 0) ? $sformatf("\"%s\" never moved (expect follow)", ex_name[e])
                        : $sformatf("the robot was %0.2f to %0.2f m from \"%s\", in %0.2f..%0.2f m for %0.0f %% of the time (expect at least %0.0f %%)",
                                    ex_t1[e], ex_t2[e], ex_name[e], ex_v1[e], ex_v2[e], 100.0 * real'(ex_c2[e]) / real'(ex_c1[e]), ex_v3[e]);
                end
                "map": begin
                    n = 0; found = 0;
                    foreach (ox[k]) if (glob(ex_name[e], oname[k])) begin
                        n++; best = 1.0e9;
                        foreach (rep_x[r]) best = minr(best, $sqrt((rep_x[r] - ox[k]) * (rep_x[r] - ox[k]) + (rep_y[r] - oy[k]) * (rep_y[r] - oy[k])));
                        if (best <= ex_v1[e]) found++;
                    end
                    foreach (plname[p]) if (glob(ex_name[e], plname[p])) begin
                        n++; best = 1.0e9;
                        foreach (rep_x[r]) best = minr(best, $sqrt((rep_x[r] - plx[p]) * (rep_x[r] - plx[p]) + (rep_y[r] - ply[p]) * (rep_y[r] - ply[p])));
                        if (best <= ex_v1[e]) found++;
                    end
                    k = 0;                                           // reports near none of them
                    foreach (rep_x[r]) begin
                        best = 1.0e9;
                        foreach (ox[q]) if (glob(ex_name[e], oname[q])) best = minr(best, $sqrt((rep_x[r] - ox[q]) * (rep_x[r] - ox[q]) + (rep_y[r] - oy[q]) * (rep_y[r] - oy[q])));
                        foreach (plname[p]) if (glob(ex_name[e], plname[p])) best = minr(best, $sqrt((rep_x[r] - plx[p]) * (rep_x[r] - plx[p]) + (rep_y[r] - ply[p]) * (rep_y[r] - ply[p])));
                        if (best > ex_v1[e]) k++;
                    end
                    ok = n > 0 && found == n && k == 0;
                    s = $sformatf("the design reported %0d of %0d %s within %0.2f m, and %0d report(s) near none of them (expect map_within_m)",
                                  found, n, ex_name[e], ex_v1[e], k);
                end
                default: begin ok = 1; s = ""; end
            endcase
            if (s != "") begin exp_ok.push_back(ok); exp_text.push_back(s); end
        end
    endfunction
    function automatic bit crossed(input int k, input string gate);
        foreach (cr_k[i]) if (cr_k[i] == k && gname[cr_g[i]] == gate) return 1;
        return 0;
    endfunction
    function automatic int n_matching_captured(input string pat);
        int n = 0;
        foreach (ox[k]) if (ocapt[k] && glob(pat, oname[k])) n++;
        return n;
    endfunction
    function automatic void split_list(input string v, ref string out[$]);
        int q = 0;
        out.delete();
        for (int j = 0; j <= v.len(); j++) if (j == v.len() || v.getc(j) == ",") begin if (j > q) out.push_back(v.substr(q, j - 1)); q = j + 1; end
    endfunction
    function automatic int list_size(input string v);
        string t[$]; split_list(v, t); return t.size();
    endfunction
    function automatic bit ex_bit(input int e, input int j); return ex_c1[e][j]; endfunction
    function automatic void set_bit(input int e, input int j); ex_c1[e][j] = 1'b1; endfunction

    // ---- talking ----------------------------------------------------------------------------------------
    // Where object k is, for the narration: in the picture or not, its columns, its bearing and its range.
    function automatic bit view_of(input int k, input real x, input real y, input real heading,
                                   output real l, output real r, output real b, output real d);
        /*verilator no_inline_task*/
        bit cols;
        real half_v;
        cols = predict_columns(k, x, y, heading, 640, l, r);
        b = bearing_deg(k, x, y, heading); d = range_m(k, x, y, heading);
        if (!(cols && r > 0.0 && l < 640.0)) return 0;
        if (okind[k] != BALL) return 1;
        half_v = $atan(240.0 / (320.0 / $tan(hfov_deg * DEG / 2.0))) / DEG;            // as in_picture(): a ball can be under the picture
        return $atan2(oz[k] + orad[k] - cam_h, d) / DEG > -cam_pitch - half_v && $atan2(oz[k] - orad[k] - cam_h, d) / DEG < -cam_pitch + half_v;
    endfunction

    function automatic void narrate(input real x, input real y, input real heading);
        /*verilator no_inline_task*/
        real l, r, b, d, px, py;
        bit vis, first;
        string s;
        px = x + cam_fwd * $cos(heading); py = y + cam_fwd * $sin(heading);
        foreach (ox[k]) begin
            if ((okind[k] == BLOCK && bsub[k] == "wall") || ohide[k]) continue;   // walls are everywhere: not narrated
            vis = view_of(k, x, y, heading, l, r, b, d);
            if (okind[k] == CYL && (px - ox[k]) * (px - ox[k]) + (py - oy[k]) * (py - oy[k]) <= orad[k] * orad[k])
                $display("%s the lens is INSIDE \"%s\": the robot has driven into it (collisions are not modelled)", stamp(), oname[k]);
            if (vis != in_view[k] && frames > 1)
                $display("%s \"%s\" has %s the camera's view (bearing %0.1f deg, range %0.2f m; the half-angle is %0.0f deg)",
                         stamp(), oname[k], sel(vis, "come into", "gone out of"), b, d, hfov_deg / 2.0);
            in_view[k] = vis;
        end
        if (frames == 1 || frames % NARRATE_FRAMES == 0) begin
            s = $sformatf("%s frame %0d, robot at (%0.3f, %0.3f) m heading %0.1f deg:", stamp(), frames, x, y, heading / DEG);
            first = 1;
            foreach (ox[k]) begin
                if ((okind[k] == BLOCK && bsub[k] == "wall") || ohide[k]) continue;
                vis = view_of(k, x, y, heading, l, r, b, d);
                s = {s, sel(first, " ", "; "), $sformatf("\"%s\" at bearing %0.1f deg, range %0.2f m, %s", oname[k], b, d,
                                                         vis ? $sformatf("columns %0.0f..%0.0f of a 640-wide picture", l, r) : "out of view")};
                first = 0;
            end
            $display("%s", s);
        end
    endfunction

    // The picture as the SENSOR sees it (upside down if the module is), for looking at.
    task automatic save_ppm(input string file);
        int fd = $fopen(file, "w");
        $fwrite(fd, "P3\n%0d %0d\n255\n", SCENE_W, SCENE_H);
        for (int i = 0; i < N; i++) $fwrite(fd, "%0d %0d %0d\n", scene[i][23:16], scene[i][15:8], scene[i][7:0]);
        $fclose(fd);
    endtask

    // ==================================================================================================
    //  The world file: load(file). One thing per line: its kind, then key=value pairs, every value in the
    //  unit its key names. A `vary` line gives a range for a value of a thing named elsewhere in the file:
    //      ball name=pingpong x_m=1.25 speed_mps=0.45 ...
    //      vary pingpong speed_mps=0.3..0.6 x_m=+-0.25
    //  A run with +seed=N (N > 0) draws each such value at random within its range, the same for the same N;
    //  without a seed (or seed 0) the vary lines are not used: the world is exactly as its plain values say.
    // ==================================================================================================
    string vary_name[$], vary_key[$], vary_val[$];       // the vary lines' ranges: whose, which value, the range
    int    vary_line[$], vary_word[$];                   // where each was written (for the draw, and for errors)
    int    vary_fidx[$]; string vary_fname[$];           // ... and in which file (0: the one load() was given)
    bit    vary_used[$];
    bit    vary_set[$];                                  // a set line: a plain value, used with or without a seed
    // include: the files read, each with a number for the draws (the first, 0, draws as it always did)
    int    wf_fidx = 0, n_files = 0;
    int    fidx_of[string];
    // repeat N dx_m=.. dy_m=.. dheading_deg=..: the next line, N times, moved on each time; copy rep_i of rep_n
    int    rep_n = 0, rep_i = 0;
    bit    rep_pending = 0;
    real   rep_dx = 0.0, rep_dy = 0.0, rep_dh = 0.0;
    int    n_auto = 1;                                    // for things without a name: wall1, box2, ...

    function automatic void wf_error(input string msg);
        /*verilator no_inline_task*/
        if (load_errors < 0) load_errors = 0;
        load_errors++;
        $display("%s ERROR in %s, line %0d: %s", stamp(), wf_name, wf_line, msg);
    endfunction

    function automatic bit [31:0] mix32(input bit [31:0] v);
        v = v ^ (v >> 16); v = v * 32'h7FEB352D; v = v ^ (v >> 15); v = v * 32'h846CA68B; v = v ^ (v >> 16);
        return v;
    endfunction
    // A number in [0, 1) for this seed and this place in the file (line, word): the same seed and place, the same
    // number, whatever else the file says.
    function automatic real draw(input int line, input int word);
        /*verilator no_inline_task*/
        bit [31:0] h;
        h = mix32(seed ^ 32'h9E3779B9);
        h = mix32(h ^ (32'(line) * 32'h85EBCA6B));        // (an included file's lines are numbered from 1,000,000 x its number)
        h = mix32(h ^ (32'(word) * 32'hC2B2AE35));
        return real'({32'd0, h}) / 4294967296.0;
    endfunction

    function automatic int str_find(input string s, input string sub);
        /*verilator no_inline_task*/
        for (int i = 0; i + sub.len() <= s.len(); i++) if (s.substr(i, i + sub.len() - 1) == sub) return i;
        return -1;
    endfunction
    function automatic bit is_digit(input byte ch); return ch >= "0" && ch <= "9"; endfunction
    // A plain decimal number as JSON or C writes it: -1, 0.45, .5, 2e-3.
    function automatic bit is_number(input string s);
        /*verilator no_inline_task*/
        int i = 0, digits = 0;
        if (s.len() == 0) return 0;
        if (s.getc(0) == "-" || s.getc(0) == "+") i++;
        while (i < s.len() && is_digit(s.getc(i))) begin i++; digits++; end
        if (i < s.len() && s.getc(i) == ".") begin i++; while (i < s.len() && is_digit(s.getc(i))) begin i++; digits++; end end
        if (digits == 0) return 0;
        if (i < s.len() && (s.getc(i) == "e" || s.getc(i) == "E")) begin
            i++; digits = 0;
            if (i < s.len() && (s.getc(i) == "-" || s.getc(i) == "+")) i++;
            while (i < s.len() && is_digit(s.getc(i))) begin i++; digits++; end
            if (digits == 0) return 0;
        end
        return i == s.len();
    endfunction

    // A number, or (from a vary line, ranged = 1 allowed) a range: "0.45+-0.15" (0.30 to 0.60) or "0.3..0.6",
    // drawn at (line, word). ok = 0 if it is none of these.
    function automatic real number(input string key, input string v, input bit range_ok, input int dline, input int dword,
                                   output bit ok, output bit ranged);
        /*verilator no_inline_task*/
        int p; real a, b, mid = 0.0, half = 0.0;
        ok = 1; ranged = 0;
        p = str_find(v, "+-");
        if (p > 0) begin
            if (!is_number(v.substr(0, p - 1)) || !is_number(v.substr(p + 2, v.len() - 1))) ok = 0;
            else begin mid = v.substr(0, p - 1).atoreal(); half = absr(v.substr(p + 2, v.len() - 1).atoreal()); ranged = 1; end
        end else begin
            p = str_find(v, "..");
            if (p > 0) begin
                if (!is_number(v.substr(0, p - 1)) || !is_number(v.substr(p + 2, v.len() - 1))) ok = 0;
                else begin
                    a = v.substr(0, p - 1).atoreal(); b = v.substr(p + 2, v.len() - 1).atoreal();
                    if (b < a) begin wf_error($sformatf("%s=%s: a range goes from the smaller to the larger (%s..%s)", key, v,
                                                        v.substr(p + 2, v.len() - 1), v.substr(0, p - 1))); return a; end
                    mid = (a + b) / 2.0; half = (b - a) / 2.0; ranged = 1;
                end
            end else if (!is_number(v)) ok = 0;
            else mid = v.atoreal();
        end
        if (!ok) begin
            wf_error($sformatf("%s=%s is not a number (write it like 0.45; a range, on a vary line, like 0.3..0.6 or +-0.15)", key, v));
            return 0.0;
        end
        if (ranged && !range_ok) begin
            wf_error($sformatf("%s=%s: a range goes on a vary line, so that the plain value is what a run without a seed uses: write %s=%s here and, on a line of its own, vary <name> %s=%s",
                               key, v, key, sel(p > 0 && str_find(v, "..") < 0, v.substr(0, (p > 0) ? p - 1 : 0), "<value>"), key, v));
            return mid;
        end
        if (!ranged) return mid;
        return mid + half * (2.0 * draw(dline, dword) - 1.0);
    endfunction

    // Colours by name, for the world file: each the colour a thing of that name is in the models' own scenes.
    localparam string COLOUR_NAMES = "red orange yellow green blue purple pink white black grey gray brown cyan magenta tennis gold cream";
    function automatic bit named_colour(input string n, output int r, output int g, output int b);
        /*verilator no_inline_task*/
        case (n)
            "red":     begin r = 208; g = 32;  b = 32;  end      // the marker
            "orange":  begin r = 255; g = 122; b = 28;  end      // a ping-pong ball
            "yellow":  begin r = 240; g = 208; b = 32;  end
            "green":   begin r = 48;  g = 160; b = 64;  end
            "blue":    begin r = 48;  g = 80;  b = 192; end      // the blue post
            "purple":  begin r = 112; g = 64;  b = 160; end
            "pink":    begin r = 240; g = 128; b = 176; end
            "white":   begin r = 244; g = 244; b = 240; end
            "black":   begin r = 20;  g = 20;  b = 20;  end      // electrical tape
            "grey", "gray": begin r = 128; g = 128; b = 128; end
            "brown":   begin r = 140; g = 110; b = 74;  end      // cardboard
            "cyan":    begin r = 48;  g = 176; b = 192; end
            "magenta": begin r = 192; g = 48;  b = 160; end
            "tennis":  begin r = 204; g = 224; b = 64;  end      // a tennis ball's yellow-green
            "gold":    begin r = 212; g = 160; b = 32;  end
            "cream":   begin r = 232; g = 224; b = 200; end
            default:   begin r = 0; g = 0; b = 0; return 0; end
        endcase
        return 1;
    endfunction

    // A colour: #RRGGBB or r,g,b (0..255 each) or a name; from a vary line also +-n after it: each channel drawn within n.
    function automatic logic [23:0] colour(input string key, input string v, input bit range_ok, input int dline, input int dword,
                                           output bit ok, output bit ranged);
        /*verilator no_inline_task*/
        int p, spread = 0, q, n;
        int c[3];
        string body, part;
        body = v; ok = 1; ranged = 0;
        p = str_find(v, "+-");
        if (p > 0) begin
            body = v.substr(0, p - 1);
            if (!is_number(v.substr(p + 2, v.len() - 1)) || str_find(v.substr(p + 2, v.len() - 1), ".") >= 0) ok = 0;
            else spread = v.substr(p + 2, v.len() - 1).atoi();
            ranged = 1;
        end
        if (ok && named_colour(body.tolower(), c[0], c[1], c[2])) ;     // a colour by name: orange, tennis, ...
        else if (ok && body.len() == 7 && body.getc(0) == "#") begin
            for (int i = 1; i < 7; i++) if (!((body.getc(i) >= "0" && body.getc(i) <= "9") || (body.getc(i) >= "a" && body.getc(i) <= "f") ||
                                              (body.getc(i) >= "A" && body.getc(i) <= "F"))) ok = 0;
            if (ok) for (int i = 0; i < 3; i++) c[i] = body.substr(1 + 2 * i, 2 + 2 * i).atohex();
        end else if (ok) begin                            // r,g,b
            n = 0; q = 0;
            for (int i = 0; i <= body.len(); i++)
                if (i == body.len() || body.getc(i) == ",") begin
                    part = (i > q) ? body.substr(q, i - 1) : "";
                    if (n < 3 && part.len() > 0 && is_number(part) && str_find(part, ".") < 0) c[n] = part.atoi(); else ok = 0;
                    n++; q = i + 1;
                end
            if (n != 3) ok = 0;
            for (int i = 0; i < 3; i++) if (ok && (c[i] < 0 || c[i] > 255)) ok = 0;
        end
        if (!ok) begin
            wf_error($sformatf("%s=%s is not a colour (write #FF7A1C, or 255,122,28, or a name: %s; a vary line can add +-n to each channel: %s=+-20)",
                               key, v, COLOUR_NAMES, key));
            return 24'h000000;
        end
        if (ranged && !range_ok) begin
            wf_error($sformatf("%s=%s: a range goes on a vary line: write %s=%s here and, on a line of its own, vary <name> %s=+-%0d",
                               key, v, key, body, key, spread));
            ranged = 0;
        end
        if (ranged)
            for (int i = 0; i < 3; i++) begin
                c[i] = c[i] + int'($floor(real'(spread) * (2.0 * draw(dline, dword * 4 + i) - 1.0) + 0.5));
                c[i] = (c[i] < 0) ? 0 : (c[i] > 255) ? 255 : c[i];
            end
        return {c[0][7:0], c[1][7:0], c[2][7:0]};
    endfunction

    // Two numbers "a,b" (band_mm=100,600, a waypoint 2.0,0.5); no ranges.
    function automatic bit pair(input string key, input string v, output real a, output real b);
        /*verilator no_inline_task*/
        int p = str_find(v, ",");
        a = 0.0; b = 0.0;
        if (p > 0 && is_number(v.substr(0, p - 1)) && is_number(v.substr(p + 1, v.len() - 1))) begin
            a = v.substr(0, p - 1).atoreal(); b = v.substr(p + 1, v.len() - 1).atoreal(); return 1;
        end
        wf_error($sformatf("%s=%s: write two numbers with a comma between them, like %s", key, v, sel(key == "band_mm", "band_mm=100,600", "2.0,0.5")));
        return 0;
    endfunction

    // The keys each kind of line takes. A key that is not here gets an error that suggests the one meant.
    function automatic string keys_of(input string kind);
        /*verilator no_inline_task*/
        case (kind)
            "robot":    return "x_m y_m heading_deg v_per_pwm_mmps deadband track_m tau_s latency_s length_mm width_mm height_mm capture_mm bin_mm bin_height_m bin_fwd_m";
            "gate":     return "name x0_m y0_m x1_m y1_m";
            "light":    return "gain tint";
            "camera":   return "height_m pitch_deg hfov_deg fwd_m";
            "sonar":    return "fwd_m half_deg height_m name left_m angle_deg trig echo noise_mm dropout max_incidence_deg";
            "floor":    return "colour grid tile_mm grout_mm grout_colour";
            "cylinder": return "name x_m y_m diameter_mm height_mm colour band_mm band_colour echo";
            "walker":   return "name x_m y_m diameter_mm height_mm colour band_mm band_colour echo speed_mps path_m start_s pause_s loop";
            "ball":     return "name x_m y_m diameter_mm colour height_m speed_mps heading_deg up_mps start_s roll_decel_mps2 bounce echo";
            "tape":     return "x0_m y0_m x1_m y1_m width_mm colour";
            "wall":     return "name x0_m y0_m x1_m y1_m height_mm thickness_mm colour echo";
            "room":     return "name x0_m y0_m x1_m y1_m height_mm thickness_mm colour echo";
            "box":      return "name x_m y_m length_mm width_mm height_mm heading_deg colour echo";
            "card":     return "name x_m y_m width_mm height_mm above_mm facing_deg colour bars bar_colour echo";
            "line", "path": return "name points_m width_mm colour loop";
            "patch":    return "name x_m y_m diameter_mm length_mm width_mm heading_deg colour";
            "bay":      return "name x_m y_m heading_deg depth_mm width_mm line_mm colour open";
            "repeat":   return "dx_m dy_m dheading_deg";             // (read by read_pass, not parse_line: for suggest())
            default:    return "";
        endcase
    endfunction
    function automatic bit has_key(input string kind, input string key);
        /*verilator no_inline_task*/
        return str_find({" ", keys_of(kind), " "}, {" ", key, " "}) >= 0;
    endfunction
    function automatic bit no_range(input string key);           // keys that cannot vary
        return key == "name" || key == "echo" || key == "loop" || key == "grid" || key == "path_m" || key == "band_mm" ||
               key == "points_m" || key == "bars" || key == "open" || key == "trig" || key == "echo" || key == "capture_mm" || key == "bin_mm";
    endfunction
    function automatic string suggest(input string kind, input string key);
        /*verilator no_inline_task*/
        /*verilator no_inline_task*/
        string units[6] = '{"_m", "_mm", "_deg", "_s", "_mps", "_mps2"};
        if (key == "color") return " (it is spelt colour here)";
        foreach (units[i]) if (has_key(kind, {key, units[i]})) return $sformatf(" (did you mean %s%s? The unit is part of the name)", key, units[i]);
        return "";
    endfunction

    // Split a line into words (spaces or tabs between them); a word that starts with # starts a comment.
    function automatic void split(input string line);
        /*verilator no_inline_task*/
        int start = -1;
        byte ch;
        toks.delete();
        for (int i = 0; i <= line.len(); i++) begin
            ch = (i < line.len()) ? line.getc(i) : 8'd32;
            if (ch == 8'd32 || ch == 8'd9 || ch == 8'd13 || ch == 8'd10) begin
                if (start >= 0) begin toks.push_back(line.substr(start, i - 1)); start = -1; end
            end else if (start < 0) begin
                if (ch == "#") return;
                start = i;
            end
        end
    endfunction

    // Does the line being read give this key?
    function automatic bit line_has(input string key);
        /*verilator no_inline_task*/
        for (int i = 1; i < toks.size(); i++) if (str_find(toks[i], {key, "="}) == 0) return 1;
        return 0;
    endfunction

    // A vary line (first pass): `vary <name> key=range ...`; the names and keys are checked when that name's line is read.
    function automatic void parse_vary(input bit is_set);
        /*verilator no_inline_task*/
        int eq;
        if (toks.size() < 3 || str_find(toks[1], "=") >= 0) begin
            wf_error("write a vary line as: vary <name> key=range ..., like  vary pingpong speed_mps=0.3..0.6 x_m=+-0.2"); return;
        end
        for (int i = 2; i < toks.size(); i++) begin
            eq = str_find(toks[i], "=");
            if (eq <= 0 || eq == toks[i].len() - 1) begin wf_error($sformatf("\"%s\": write each range as key=range", toks[i])); continue; end
            if (!is_set && str_find(toks[i], "+-") < 0 && str_find(toks[i], "..") < 0) begin
                wf_error($sformatf("vary %s %s: a vary line gives a range: lo..hi, or +-n round the value on %s's own line", toks[1], toks[i], toks[1]));
                continue;
            end
            vary_name.push_back(toks[1]); vary_key.push_back(toks[i].substr(0, eq - 1)); vary_val.push_back(toks[i].substr(eq + 1, toks[i].len() - 1));
            vary_line.push_back(wf_line); vary_word.push_back(i); vary_used.push_back(0);
            vary_fidx.push_back(wf_fidx); vary_fname.push_back(wf_name); vary_set.push_back(is_set);
        end
    endfunction

    // One line (second pass): its kind and its key=value words, into the world. With a seed, a value that a vary line
    // gives a range for is drawn from that range instead.
    function automatic void parse_line();
        /*verilator no_inline_task*/
        string kind, key, v, name = "", base = "", who = "", wbase = "", got = "", path = "", points = "", line_sampled = "", bars = "", open_v = "front";
        real val, x = 0.0, y = 0.0, a, b, band_lo = 1.0, band_hi = 0.0;
        real diameter = -1.0, height = -1.0, speed = 0.0, heading = 0.0, up = 0.0, start = 0.0, decel = 0.03, rest = 0.85;
        real above = 0.0, pause = 0.0, x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0, width = 50.0;
        real c_h = -1.0, c_p = -1000.0, c_f = -1.0, c_fw = -1.0, s_half = -1.0;
        real r_len = -1.0, r_wid = -1.0, r_ht = -1.0;
        real blen = -1.0, thick = -1.0, depth = -1.0, line_w = -1.0, above_mm = -1.0, facing = 180.0, s_left = 0.0, s_ang = 0.0;
        real bin_l = 0.0, bin_w = 0.0, bin_hh = -1.0, bin_f = -1.0e9;
        real s_inc = -1.0;
        real cap_d = 0.0, cap_w = 0.0, l_gain = -1.0, s_noise = 0.0, s_drop = 0.0, tile_mm = -1.0, grout_mm = -1.0;
        real pxs[$], pys[$];
        logic [23:0] rgb = 24'h000000, band_rgb = 24'h000000, bar_rgb = 24'h141414;
        bit  have_rgb = 0, have_band_rgb = 0, ok, ranged, echo = 1, loop = 0, grid = 1, varied, named_kind, has_fw;
        int  eq, k, q, dline, dword, cur_line, slot = 1, vline = 0, trig = -1, echo_pin = -1;
        string wf_name_save;
        cur_line = wf_line;
        kind = toks[0].tolower();
        if (keys_of(kind) == "" || kind == "repeat") begin
            wf_error($sformatf("\"%s\": a line starts with robot, camera, sonar, floor, light, ball, cylinder, walker, tape, line, path, patch, bay, wall, room, box, card, gate, vary, set, expect, event, repeat or include",
                               toks[0]));
            return;
        end
        named_kind = kind != "robot" && kind != "camera" && kind != "floor" && kind != "tape" && kind != "sonar" && kind != "light";
        for (int i = 1; i < toks.size(); i++) begin
            if (str_find(toks[i], "name=") == 0) base = toks[i].substr(5, toks[i].len() - 1);
            if (kind == "sonar" && str_find(toks[i], "trig=") == 0 && toks[i].len() > 5) trig = toks[i].substr(5, toks[i].len() - 1).atoi();
            if (kind == "sonar" && str_find(toks[i], "echo=") == 0 && toks[i].len() > 5) echo_pin = toks[i].substr(5, toks[i].len() - 1).atoi();
        end
        if (kind == "sonar") begin
            // which sensor: the one on J3's pins, or the front one (no name, "sonar" or "front"), is sensor 1; another
            // name is a new sensor
            if (trig == 27 || echo_pin == 29 || base == "" || base == "sonar" || base == "front" || base == sp_name[1]) slot = 1;
            else if (sonar_called(base) > 0) begin wf_error($sformatf("there is already an ultrasonic sensor called \"%s\"", base)); return; end
            else if (n_sonars >= 3) begin wf_error("at most three ultrasonic sensors (the Robot Adaptor Board has three sensor headers)"); return; end
            else slot = n_sonars + 1;
            if (trig < 0) trig = (slot == 1) ? sp_trig[1] : pin_free(35) ? 35 : 30;      // the next free header: J4 (2026), then the spare one
            if (echo_pin < 0) echo_pin = (trig == 27) ? 29 : (trig == 35) ? 34 : (trig == 30) ? 32 : -1;
            if (base == "") base = "sonar";
        end
        name = (rep_n > 1 && base != "") ? $sformatf("%s_%0d", base, rep_i + 1) : base;     // a repeated thing: name_1, name_2, ...
        who = (named_kind || kind == "sonar") ? name : kind;
        wbase = (named_kind || kind == "sonar") ? base : kind;     // the name vary lines use (a repeated thing's, without _n)
        if (kind == "sonar" && slot == 1 && base == "sonar") name = sp_name[1];   // the front sensor keeps its name
        // the vary lines for this line: check them (with or without a seed); with a seed, a value they vary that this
        // line does not give is added to the line, as if written there
        if (wbase != "") foreach (vary_name[j]) if (vary_name[j] == wbase) begin
            vary_used[j] = 1;
            wf_line = vary_line[j]; wf_name_save = wf_name; wf_name = vary_fname[j];
            if (!has_key(kind, vary_key[j]))
                wf_error($sformatf("vary %s: a %s has no \"%s\"%s; it takes: %s", wbase, kind, vary_key[j], suggest(kind, vary_key[j]), keys_of(kind)));
            else if (no_range(vary_key[j])) wf_error($sformatf("vary %s %s=%s: %s cannot vary", wbase, vary_key[j], vary_val[j], vary_key[j]));
            else if (!vary_set[j] && !line_has(vary_key[j]) && str_find(vary_val[j], "+-") == 0)
                wf_error($sformatf("vary %s %s=%s: +-n is round the value on the %s line, which gives no %s: give one there, or a range lo..hi here",
                                   wbase, vary_key[j], vary_val[j], kind, vary_key[j]));
            else if (!line_has(vary_key[j]) && (seed != 0 || vary_set[j])) toks.push_back({vary_key[j], "=", vary_val[j]});
            wf_line = cur_line; wf_name = wf_name_save;
        end
        for (int i = 1; i < toks.size(); i++) begin
            eq = str_find(toks[i], "=");
            if (eq <= 0 || eq == toks[i].len() - 1) begin
                wf_error($sformatf("\"%s\": write each value as key=value, with no spaces round the =", toks[i])); continue;
            end
            key = toks[i].substr(0, eq - 1); v = toks[i].substr(eq + 1, toks[i].len() - 1);
            if (!has_key(kind, key)) begin
                wf_error($sformatf("a %s has no \"%s\"%s; it takes: %s", kind, key, suggest(kind, key), keys_of(kind))); continue;
            end
            if (str_find({" ", got, " "}, {" ", key, " "}) >= 0) begin wf_error($sformatf("%s is given twice", key)); continue; end
            got = {got, " ", key};
            // a vary line for this value? (only with a seed): its range, drawn at its own place in the file (a repeated
            // thing's copies each draw for themselves)
            varied = 0; dline = cur_line; dword = i;
            if (seed != 0 && wbase != "") foreach (vary_name[j]) if (!vary_set[j] && vary_name[j] == wbase && vary_key[j] == key && !no_range(key)) begin
                v = (str_find(vary_val[j], "+-") == 0) ? {v, vary_val[j]} : vary_val[j];   // +-n: round this line's value
                varied = 1; dline = vary_line[j] + 1000000 * vary_fidx[j]; dword = vary_word[j] + 1000 * rep_i; vline = vary_line[j];
            end
            if (wbase != "") foreach (vary_name[j]) if (vary_set[j] && vary_name[j] == wbase && vary_key[j] == key) begin
                v = vary_val[j]; varied = 0;                    // a set line: this value, whatever the seed
            end
            if (key == "name" || (kind == "sonar" && (key == "trig" || key == "echo"))) begin   // (echo= elsewhere: heard or not)
                if (key == "name") begin
                    for (int j = 0; j < v.len(); j++)
                        if (!((v.getc(j) >= "a" && v.getc(j) <= "z") || (v.getc(j) >= "A" && v.getc(j) <= "Z") || is_digit(v.getc(j)) || v.getc(j) == "_" || v.getc(j) == "-"))
                            begin wf_error($sformatf("name=%s: a name is letters, digits, _ and - only", v)); break; end
                end else if (key == "trig" && !(v == "27" || v == "30" || v == "35"))
                    wf_error($sformatf("trig=%s: a sensor's TRIG is GPIO_1[27] (J3), [35] (J4 on the 2026 board) or [30] (the 2025 board's spare header): write trig=27, 35 or 30", v));
                else if (key == "echo" && !(v == "29" || v == "32" || v == "34"))
                    wf_error($sformatf("echo=%s: a sensor's ECHO is GPIO_1[29] (J3), [34] (J4 on the 2026 board) or [32] (the 2025 board's spare header): write echo=29, 34 or 32", v));
                continue;
            end
            if (key == "colour" || key == "band_colour" || key == "bar_colour" || key == "tint" || key == "grout_colour") begin
                if (key == "colour" || key == "tint") begin rgb = colour(key, v, varied, dline, dword, ok, ranged); have_rgb = ok; end
                else if (key == "band_colour" || key == "grout_colour") begin band_rgb = colour(key, v, varied, dline, dword, ok, ranged); have_band_rgb = ok; end
                else bar_rgb = colour(key, v, varied, dline, dword, ok, ranged);
                if (ok && ranged) line_sampled = {line_sampled, $sformatf(" %s=#%06X", key, (key == "colour") ? rgb : (key == "band_colour") ? band_rgb : bar_rgb)};
                continue;
            end
            if (key == "path_m") begin path = v; continue; end
            if (key == "points_m") begin points = v; continue; end
            if (key == "bars") begin
                for (int j = 0; j < v.len(); j++) if (v.getc(j) != "0" && v.getc(j) != "1") begin
                    wf_error($sformatf("bars=%s: write the bars from the left as 1 (a bar) and 0 (a gap), like bars=1011001", v)); break;
                end
                bars = v; continue;
            end
            if (key == "open") begin
                if (v != "front" && v != "none") wf_error($sformatf("open=%s: a bay is open at the front (open=front, the default) or closed all round (open=none)", v));
                open_v = v; continue;
            end
            if (key == "band_mm") begin if (pair(key, v, a, b)) begin band_lo = a / 1000.0; band_hi = b / 1000.0; end continue; end
            if (key == "bin_mm") begin
                if (pair(key, v, a, b)) begin
                    if (a <= 0.0 || b <= 0.0) wf_error("bin_mm=length,width: both more than 0 (mm: the bin's opening, along the robot and across it)");
                    else begin bin_l = a / 1000.0; bin_w = b / 1000.0; end
                end
                continue;
            end
            if (key == "capture_mm") begin
                if (pair(key, v, a, b)) begin
                    if (a <= 0.0 || b <= 0.0) wf_error("capture_mm=depth,width: both more than 0 (mm: how far ahead of the front, how wide)");
                    else begin cap_d = a / 1000.0; cap_w = b / 1000.0; end
                end
                continue;
            end
            if (key == "echo" || key == "loop" || key == "grid") begin
                if (v != "0" && v != "1") begin wf_error($sformatf("%s=%s: write 1 (yes) or 0 (no)", key, v)); continue; end
                if (key == "echo") echo = (v == "1"); else if (key == "loop") loop = (v == "1"); else grid = (v == "1");
                continue;
            end
            if (varied && str_find(v, "+-") < 0 && str_find(v, "..") < 0) begin
                wf_line = vline; wf_error($sformatf("vary %s %s=%s is not a range (write lo..hi, or +-n round the value on the %s line)", wbase, key, v, kind));
                wf_line = cur_line; varied = 0;
            end
            val = number(key, v, varied, dline, dword, ok, ranged);
            if (!ok) continue;
            if (rep_i > 0) begin                                  // a repeated thing's copy: moved on, and turned
                if (key == "x_m" || key == "x0_m" || key == "x1_m") val += rep_dx * real'(rep_i);
                else if (key == "y_m" || key == "y0_m" || key == "y1_m") val += rep_dy * real'(rep_i);
                else if (key == "heading_deg" || key == "facing_deg") val += rep_dh * real'(rep_i);
            end
            // the value used, after a repeated copy's offset
            if (ranged) line_sampled = {line_sampled, (key == "deadband") ? $sformatf(" %s=%0d", key, int'($floor(val + 0.5))) : $sformatf(" %s=%0.4g", key, val)};
            case (key)
                "x_m": x = val;                   "y_m": y = val;                 "heading_deg": heading = val;
                "diameter_mm": diameter = val;    "height_mm": height = val;      "speed_mps": speed = val;
                "up_mps": up = val;               "start_s": start = val;         "roll_decel_mps2": decel = val;
                "bounce": rest = val;             "pause_s": pause = val;         "width_mm": width = val;
                "x0_m": x0 = val; "y0_m": y0 = val; "x1_m": x1 = val; "y1_m": y1 = val;
                "height_m": if (kind == "ball") above = val; else c_h = val;
                "pitch_deg": c_p = val;           "hfov_deg": c_f = val;          "fwd_m": c_fw = val;
                "half_deg": s_half = val;         "length_mm": if (kind == "robot") r_len = val; else blen = val;
                "v_per_pwm_mmps": robot_v_step = val / 1000.0;
                "deadband": robot_deadband = int'($floor(val + 0.5));
                "track_m": robot_track = val;     "tau_s": robot_tau = val;       "latency_s": robot_latency = val;
                "thickness_mm": thick = val;      "depth_mm": depth = val;        "line_mm": line_w = val;
                "above_mm": above_mm = val;       "facing_deg": facing = val;
                "left_m": s_left = val;           "angle_deg": s_ang = val;
                "gain": l_gain = val;             "noise_mm": s_noise = val;      "dropout": s_drop = val;
                "max_incidence_deg": s_inc = val;
                "tile_mm": tile_mm = val;         "grout_mm": grout_mm = val;
                "bin_height_m": bin_hh = val;     "bin_fwd_m": bin_f = val;
                default: ;
            endcase
            if (kind == "robot" && key == "width_mm") r_wid = val;
            if (kind == "robot" && key == "height_mm") r_ht = val;
        end
        // the rules every kind of line must keep
        if ((kind == "ball" || kind == "cylinder" || kind == "walker" || kind == "box" || kind == "card" || kind == "patch" || kind == "bay") &&
            !(str_find({got, " "}, " x_m ") >= 0 && str_find({got, " "}, " y_m ") >= 0))
            wf_error($sformatf("a %s needs x_m and y_m (where it %s, in metres)", kind, sel(kind == "ball" || kind == "walker", "starts", "is")));
        if (kind == "gate" && base == "") wf_error("a gate needs a name (expect contact=... through=<name> uses it)");
        if ((kind == "tape" || kind == "wall" || kind == "room" || kind == "gate") &&
            !(str_find({got, " "}, " x0_m ") >= 0 && str_find({got, " "}, " y0_m ") >= 0 && str_find({got, " "}, " x1_m ") >= 0 && str_find({got, " "}, " y1_m ") >= 0))
            wf_error((kind == "room") ? "a room needs x0_m, y0_m, x1_m and y1_m (two opposite corners of the floor inside it, in metres)"
                                      : $sformatf("a %s needs x0_m, y0_m, x1_m and y1_m (its two ends, in metres)", kind));
        if (kind == "room" && got != "" && (x0 == x1 || y0 == y1)) wf_error("a room's two corners must differ in both x and y");
        if (kind == "walker" && path == "") wf_error("a walker needs path_m: the waypoints it walks to, like path_m=2.0,0;2.0,1.5");
        if ((kind == "line" || kind == "path") && points == "") wf_error($sformatf("a %s needs points_m: the points it goes through, like points_m=0,0;1,0;1.5,0.5", kind));
        if ((kind == "ball" || kind == "cylinder" || kind == "walker") && name == "")
            wf_error($sformatf("a %s needs a name (name=..., letters, digits, _ and -), for the narration and for vary lines", kind));
        if ((diameter > -0.5 && diameter <= 0.0) || (height > -0.5 && height <= 0.0)) wf_error("a diameter or a height must be more than 0");
        if ((blen > -0.5 && blen <= 0.0) || (thick > -0.5 && thick <= 0.0) || (depth > -0.5 && depth <= 0.0) || (line_w > -0.5 && line_w <= 0.0) ||
            (kind != "tape" && str_find({got, " "}, " width_mm ") >= 0 && width <= 0.0))
            wf_error("a length, width, thickness or depth must be more than 0");
        if (rest < 0.0 || rest > 1.0) wf_error($sformatf("bounce=%0.2f: the share of its speed a ball keeps in a bounce is 0 to 1", rest));
        if (s_drop < 0.0 || s_drop > 1.0) wf_error($sformatf("dropout=%0.2f: the chance a reading is lost is 0 to 1", s_drop));
        if (s_noise < 0.0) wf_error("noise_mm: how far a reading can be off, 0 or more");
        if (kind == "light" && str_find({got, " "}, " gain ") >= 0 && l_gain < 0.0) wf_error("gain: 0 or more (1: as given)");
        if (kind != "sonar" && name != "" && find(name) >= 0) wf_error($sformatf("there is already something called \"%s\"", name));
        if (kind == "sonar" && (trig == 27 || trig == 30 || trig == 35) && (echo_pin < 0 || !pins_free(slot, trig, echo_pin)))
            wf_error($sformatf("trig=%0d echo=%0d: another ultrasonic sensor has one of these pins (J3 is trig=27 echo=29, J4 trig=35 echo=34, the spare header trig=30 echo=32)",
                               trig, echo_pin));
        // the points of a line or a walker's path: x,y;x,y;... (a repeated copy moved on too)
        if (points != "") begin
            q = 0;
            for (int j = 0; j <= points.len(); j++)
                if (j == points.len() || points.getc(j) == ";") begin
                    if (j > q && pair("points_m", points.substr(q, j - 1), a, b)) begin
                        pxs.push_back(a + rep_dx * real'(rep_i)); pys.push_back(b + rep_dy * real'(rep_i));
                    end
                    q = j + 1;
                end
            if (pxs.size() < 2) wf_error("a line needs at least two points");
        end
        if (line_sampled != "") sampled = {sampled, " ", who, ":", line_sampled.substr(1, line_sampled.len() - 1)};
        has_fw = str_find({got, " "}, " fwd_m ") >= 0;            // given (it may be negative: behind the turning centre)
        if (load_errors > 0) return;                              // after a mistake, only look for more mistakes
        if (name == "" && named_kind) begin                       // a name for the narration
            name = (kind == "room" && find("room_north") < 0) ? "room" : $sformatf("%s%0d", kind, n_auto);
            n_auto++;
        end
        case (kind)
            "robot": begin
                robot_x = x; robot_y = y; robot_heading_deg = heading; robot_given = 1;
                if (cap_d > 0.0) begin cap_depth = cap_d; cap_width = cap_w; end
                if (bin_l > 0.0) begin bin_len = bin_l; bin_wid = bin_w; bin_h = bin_hh; bin_fwd = bin_f; end
                if (r_len > 0.0) rob_len = r_len / 1000.0;
                if (r_wid > 0.0) rob_wid = r_wid / 1000.0;
                if (r_ht > 0.0) rob_ht = r_ht / 1000.0;
            end
            "camera": set_camera((c_h >= 0.0) ? c_h : cam_h, (c_p > -999.0) ? c_p : cam_pitch, (c_f > 0.0) ? c_f : hfov_deg, has_fw ? c_fw : cam_fwd);
            "sonar": begin
                if (slot == 1) begin                              // sensor 1: as before, and named, moved across, turned or re-pinned if given
                    if (c_h >= 0.0) sonar_h = c_h; if (has_fw) sonar_fwd = c_fw; if (s_half > 0.0) sonar_half = s_half;
                    sp_left[1] = s_left; sp_ang[1] = s_ang; sp_trig[1] = trig; sp_echo[1] = echo_pin; sp_noise[1] = s_noise; sp_drop[1] = s_drop;
                    sp_inc[1] = (s_inc > 0.0) ? s_inc : SONAR_MAX_INC_DEG;
                    if (base != "sonar") sp_name[1] = name;
                    if (base != "sonar" || s_left != 0.0 || s_ang != 0.0 || trig != 27) sp_moved = 1;
                end else
                begin
                    set_sonar(slot, name, has_fw ? c_fw : 0.10, s_left, s_ang, (s_half > 0.0) ? s_half : SONAR_HALF_DEG,
                              (c_h >= 0.0) ? c_h : SONAR_HEIGHT_M, trig, echo_pin);
                    sp_noise[slot] = s_noise; sp_drop[slot] = s_drop; sp_inc[slot] = (s_inc > 0.0) ? s_inc : SONAR_MAX_INC_DEG;
                end
            end
            "floor": begin
                if (have_rgb) begin floor_rgb = rgb; horizon_rgb = mix_rgb(rgb, 24'hFFFFFF, 0.2); grid_rgb = scale_rgb(rgb, 0.76); end
                grid_on = grid;
                if (tile_mm > 0.0) grid_step = tile_mm / 1000.0;
                if (grout_mm > 0.0 || tile_mm > 0.0) grid_half = ((grout_mm > 0.0) ? grout_mm : 12.0) / 2000.0 / grid_step;
                if (have_band_rgb) grid_rgb = band_rgb;
            end
            "tape": add_tape(x0, y0, x1, y1, width / 1000.0, have_rgb ? rgb : 24'hE0E0D8);
            "line", "path": add_line(pxs, pys, ((str_find({got, " "}, " width_mm ") >= 0) ? width : 19.0) / 1000.0, have_rgb ? rgb : 24'h141414, loop);
            "patch": begin
                if (diameter > 0.0) add_disc(x, y, diameter / 2000.0, have_rgb ? rgb : 24'h30A040);
                else add_patch(x, y, ((blen > 0.0) ? blen : 200.0) / 1000.0, ((str_find({got, " "}, " width_mm ") >= 0) ? width : 200.0) / 1000.0,
                               heading * DEG, have_rgb ? rgb : 24'h30A040);
                pname[pname.size() - 1] = name;
                add_place(name, diameter > 0.0, x, y, heading * DEG, (diameter > 0.0) ? diameter / 2000.0 : ((blen > 0.0) ? blen : 200.0) / 2000.0,
                          (diameter > 0.0) ? diameter / 2000.0 : ((str_find({got, " "}, " width_mm ") >= 0) ? width : 200.0) / 2000.0);
            end
            "bay": begin
                add_bay(x, y, heading * DEG, ((depth > 0.0) ? depth : 400.0) / 1000.0, ((str_find({got, " "}, " width_mm ") >= 0) ? width : 350.0) / 1000.0,
                        ((line_w > 0.0) ? line_w : 19.0) / 1000.0, have_rgb ? rgb : 24'hE8E8E0, open_v == "front");
                add_place(name, 0, x, y, heading * DEG, ((depth > 0.0) ? depth : 400.0) / 2000.0, ((str_find({got, " "}, " width_mm ") >= 0) ? width : 350.0) / 2000.0);
            end
            "light": begin if (l_gain >= 0.0) light_gain = l_gain; if (have_rgb) light_tint = rgb; end
            "gate": begin gname.push_back(name); gx0.push_back(x0); gy0.push_back(y0); gx1.push_back(x1); gy1.push_back(y1); end
            "wall": begin
                k = add_wall(x0, y0, x1, y1, ((height > 0.0) ? height : 500.0) / 1000.0, ((thick > 0.0) ? thick : 20.0) / 1000.0,
                             have_rgb ? rgb : 24'hB8B4AC, name);
                set_echo(k, echo);
            end
            "room": begin
                add_room(minr(x0, x1), minr(y0, y1), maxr(x0, x1), maxr(y0, y1), ((height > 0.0) ? height : 500.0) / 1000.0,
                         ((thick > 0.0) ? thick : 20.0) / 1000.0, have_rgb ? rgb : 24'hC8C4BA, name);
                if (!echo) for (int j = ox.size() - 4; j < ox.size(); j++) set_echo(j, 0);
            end
            "box": begin
                k = add_block("box", x, y, ((blen > 0.0) ? blen : 300.0) / 1000.0, ((str_find({got, " "}, " width_mm ") >= 0) ? width : 300.0) / 1000.0,
                              0.0, ((height > 0.0) ? height : 300.0) / 1000.0, heading * DEG, have_rgb ? rgb : 24'h8C6E4A, name);
                set_echo(k, echo);
            end
            "card": begin
                k = add_card(x, y, ((str_find({got, " "}, " width_mm ") >= 0) ? width : 210.0) / 1000.0, ((height > 0.0) ? height : 297.0) / 1000.0,
                             ((above_mm > 0.0) ? above_mm : 0.0) / 1000.0, facing * DEG, have_rgb ? rgb : 24'hF4F4F0, bars, bar_rgb, name);
                set_echo(k, echo);
            end
            "ball": begin
                k = add_ball(x, y, above, ((diameter > 0.0) ? diameter : 40.0) / 1000.0, have_rgb ? rgb : 24'hFF7A1C, name);
                set_ball_physics(k, decel, rest);
                if (speed != 0.0 || up != 0.0 || start != 0.0) set_motion(k, speed, heading, up, start);
                set_echo(k, echo);
            end
            "cylinder", "walker": begin
                if (kind == "cylinder") k = add_cylinder(x, y, ((diameter > 0.0) ? diameter : 120.0) / 2000.0, ((height > 0.0) ? height : 300.0) / 1000.0,
                                                         have_rgb ? rgb : 24'hD02020, name);
                else begin
                    k = add_walker(x, y, ((diameter > 0.0) ? diameter : 300.0) / 2000.0, ((height > 0.0) ? height : 1700.0) / 1000.0,
                                   have_rgb ? rgb : 24'h404850, name, (speed > 0.0) ? speed : 0.3, pause, loop, start);
                    q = 0;                                        // the waypoints: x,y;x,y;... (a repeated copy's moved on too)
                    for (int j = 0; j <= path.len(); j++)
                        if (j == path.len() || path.getc(j) == ";") begin
                            if (j > q && pair("path_m", path.substr(q, j - 1), a, b)) add_waypoint(k, a + rep_dx * real'(rep_i), b + rep_dy * real'(rep_i));
                            q = j + 1;
                        end
                end
                if (band_lo <= band_hi) set_band(k, band_lo, band_hi, have_band_rgb ? band_rgb : orgb[k]);
                set_echo(k, echo);
            end
            default: ;
        endcase
    endfunction

    // Read a world file: load(file, mistakes) (a task: it hands the file to the world's own reader, below, and waits
    // for it, without time passing). mistakes = how many were found, each reported with its line; 0 = all read.
    string load_request = "";
    bit    load_done = 0;
    task automatic load(input string file, output int mistakes);
        load_request = file;
        wait (load_done);
        mistakes = load_errors;
    endtask
    // The reader runs here, in the world's own process, so that Verilator keeps one copy of the parser in the C++
    // (a function called from a bench is copied into it; the parser in every bench's start-up made 2 MB more C++).
    initial begin : file_reader
        wait (load_request != "");
        void'(read_file(load_request));
        load_done = 1;
    end
    function automatic int read_file(input string file);
        /*verilator no_inline_task*/
        int s;
        wf_name = file; load_errors = 0;
        if ($value$plusargs("seed=%d", s)) seed = s;
        for (int pass = 1; pass <= 2; pass++) begin             // 1: the vary lines; 2: everything else
            read_pass(file, pass);
            if (load_errors > 0 && pass == 1 && n_files == 0) return load_errors;   // the file itself cannot be opened
        end
        wf_name = file; wf_fidx = 0;
        // robot, camera, sonar and floor are there even without their lines (with the models' own values): a vary line
        // for one whose line is missing is used as if the file had the line with nothing on it
        foreach (vary_name[j]) if (!vary_used[j] && (vary_name[j] == "robot" || vary_name[j] == "camera" || vary_name[j] == "sonar" || vary_name[j] == "floor" || vary_name[j] == "light")) begin
            wf_line = vary_line[j]; wf_name = vary_fname[j]; wf_fidx = vary_fidx[j];
            toks.delete(); toks.push_back(vary_name[j]);
            parse_line();
        end
        wf_name = file;
        if (load_errors == 0) check_goals();                  // the names the expect and event lines use
        foreach (vary_name[j]) if (!vary_used[j]) begin
            wf_line = vary_line[j]; wf_name = vary_fname[j];
            wf_error($sformatf("%s %s: nothing in the file is called \"%s\" (a thing's name=, or robot, camera, sonar, floor, light)",
                               sel(vary_set[j], "set", "vary"), vary_name[j], vary_name[j]));
        end
        wf_name = file;
        if (load_errors > 0) $display("%s %0d mistake(s) in %s: nothing was added to the world. Fix them and run again.", stamp(), load_errors, file);
        else if (VERBOSE) $display("%s read %s: %0d object(s), %0d tape(s), %0d varied value(s)%s", stamp(), file, ox.size(), tx0.size(), vary_name.size(),
                                   sel(vary_name.size() == 0, "", sel(seed == 0, " (not used: no +seed, so the plain values)",
                                                                      $sformatf("; seed %0d drew:%s", seed, sampled))));
        return load_errors;
    endfunction

    // A plain number (no range) for an expect or an event line; a mistake is reported, and gives 0. (Its callers take
    // the result into a variable with no initial value first: Verilator 5.050 otherwise folds an initialised local that
    // a no_inline_task function's result is written into back to its initial value.)
    function automatic real plain_number(input string key, input string v);
        /*verilator no_inline_task*/
        if (is_number(v)) return v.atoreal();
        wf_error($sformatf("%s=%s is not a number (write it like 0.45)", key, v));
        return 0.0;
    endfunction

    // An expect line: one goal (and its words), or two for visit= with avoid=.
    function automatic void parse_expect();
        /*verilator no_inline_task*/
        string key, v, kind, name, list, via, avoid_list, goal_key;
        real v1, v2, v3, wthn, val, nv; int n, eq, p; bit flag, ok, ranged;
        kind = ""; name = ""; list = ""; via = ""; avoid_list = ""; goal_key = ""; v1 = -1.0; v2 = 0.0; v3 = -1.0; wthn = 0.25; n = 1; flag = 0;
        for (int i = 1; i < toks.size(); i++) begin
            eq = str_find(toks[i], "=");
            if (eq <= 0 || eq == toks[i].len() - 1) begin wf_error($sformatf("\"%s\": write each part of an expect line as key=value", toks[i])); continue; end
            key = toks[i].substr(0, eq - 1); v = toks[i].substr(eq + 1, toks[i].len() - 1);
            // one goal per expect line: a second goal would otherwise replace the first without a word
            if (key == "stop_within_m" || key == "never_touch" || key == "visit" || key == "contact" || key == "collected" ||
                key == "follow" || key == "map_within_m" || key == "react_within_s") begin
                if (goal_key != "") begin
                    wf_error($sformatf("one goal per expect line: %s= and %s= are two goals; put each on its own expect line", goal_key, key));
                    continue;
                end
                goal_key = key;
            end
            if (key == "stop_within_m") begin kind = "stop"; nv = plain_number(key, v); v1 = nv; end
            else if (key == "of") begin name = v; end
            else if (key == "min_m") begin nv = plain_number(key, v); v2 = nv; end
            else if (key == "by_s") begin nv = plain_number(key, v); v3 = nv; end
            else if (key == "never_touch") begin kind = "never_touch"; name = v; end
            else if (key == "visit") begin kind = "visit"; list = v; end
            else if (key == "avoid") begin avoid_list = v; end
            else if (key == "within_m") begin nv = plain_number(key, v); wthn = nv; end
            else if (key == "in_order") begin flag = (v == "1"); end
            else if (key == "contact") begin kind = "contact"; name = v; end
            else if (key == "through") begin via = v; end
            else if (key == "collected") begin kind = "collected"; name = v; end
            else if (key == "count") begin nv = plain_number(key, v); val = nv; n = int'(val); end
            else if (key == "follow") begin kind = "follow"; name = v; end
            else if (key == "between_m") begin
                    p = str_find(v, "..");
                    if (p <= 0 || !is_number(v.substr(0, p - 1)) || !is_number(v.substr(p + 2, v.len() - 1)))
                        wf_error($sformatf("between_m=%s: write the band as lo..hi in metres, like between_m=0.6..1.2", v));
                    else begin v1 = v.substr(0, p - 1).atoreal(); v2 = v.substr(p + 2, v.len() - 1).atoreal(); end
                end
            else if (key == "for_pct") begin nv = plain_number(key, v); v3 = nv; end
            else if (key == "map_within_m") begin kind = "map"; nv = plain_number(key, v); v1 = nv; end
            else if (key == "max_s") begin nv = plain_number(key, v); expect_max_s = nv; end
            else if (key == "run_to_end") begin expect_to_end = (v == "1"); end
            else if (key == "react_within_s") begin kind = "react"; nv = plain_number(key, v); v1 = nv; end
            else if (key == "after") begin name = v; end
            else wf_error($sformatf("an expect line has no \"%s\"; it takes stop_within_m= (of=, min_m=, by_s=), never_touch=, visit= (within_m=, in_order=1, avoid=), avoid=, contact= (through=), collected= (count=), follow= (between_m=, for_pct=), map_within_m= (of=), react_within_s= (after=), max_s= and run_to_end=1",
                                            key));
        end
        if (kind == "" && avoid_list == "" && expect_max_s < 0.0 && !expect_to_end) begin wf_error("an expect line says what the robot must do: stop_within_m=, never_touch=, visit=, avoid=, contact=, collected=, follow=, map_within_m= or max_s="); return; end
        if (kind == "react" && name == "") wf_error("react_within_s needs after=<an event's name>: the event the design reacts to");
        if ((kind == "stop" || kind == "map") && name == "") wf_error($sformatf("%s needs of=<name>: of what", sel(kind == "stop", "stop_within_m", "map_within_m")));
        if (kind == "follow" && (v1 < 0.0 || v3 < 0.0)) wf_error("follow= needs between_m=lo..hi and for_pct=N (the share of the time in the band)");
        if (kind != "") push_expect(kind, name, list, via, v1, v2, v3, n, flag, wthn);
        if (avoid_list != "") push_expect("avoid", "", avoid_list, "", wthn, 0.0, -1.0, 0, 0, wthn);
    endfunction
    function automatic void push_expect(input string kind, input string name, input string list, input string via, input real v1, input real v2,
                                        input real v3, input int n, input bit flag, input real wthn);
        ex_kind.push_back(kind); ex_name.push_back(name); ex_list.push_back((kind == "contact") ? via : list);
        ex_v1.push_back((kind == "visit" || kind == "avoid") ? wthn : v1); ex_v2.push_back(v2); ex_v3.push_back(v3);
        ex_n.push_back(n); ex_flag.push_back(flag); ex_line.push_back(wf_line);
        ex_t1.push_back(-1.0); ex_t2.push_back(-1.0); ex_m1.push_back(0.0); ex_c1.push_back(0); ex_c2.push_back(0);
    endfunction

    // An event line: when (at_s=, when=robot_x_m>1.0, or near=<name> within_m=), and what (release=<name>).
    function automatic void parse_event();
        /*verilator no_inline_task*/
        string key, v, var_, op, nr_name, act, target, ename;
        real at_time, val, wthn; int eq, p, dline, dword; real nv; bit ok, ranged, varied;
        var_ = ""; op = ""; nr_name = ""; act = ""; target = ""; at_time = -1.0; val = 0.0; wthn = 0.25;
        ename = $sformatf("event%0d", evt_act.size() + 1);
        for (int i = 1; i < toks.size(); i++) if (str_find(toks[i], "name=") == 0) ename = toks[i].substr(5, toks[i].len() - 1);
        foreach (vary_name[j]) if (vary_name[j] == ename) begin
            vary_used[j] = 1;
            if (vary_key[j] != "at_s") begin
                eq = wf_line; wf_line = vary_line[j];
                wf_error($sformatf("vary %s %s=: an event's vary line takes at_s= only", ename, vary_key[j]));
                wf_line = eq;
            end
        end
        for (int i = 1; i < toks.size(); i++) begin
            eq = str_find(toks[i], "=");
            if (eq <= 0) begin
                if (act != "" && target == "") begin target = toks[i]; continue; end    // do=release <name>
                wf_error($sformatf("\"%s\": write each part of an event line as key=value", toks[i])); continue;
            end
            key = toks[i].substr(0, eq - 1); v = toks[i].substr(eq + 1, toks[i].len() - 1);
            if (key == "name") continue;
            if (key == "at_s") begin                              // a vary line can give a range for it (with a seed), a set line a value
                varied = 0; dline = wf_line; dword = i;
                if (seed != 0) foreach (vary_name[j]) if (!vary_set[j] && vary_name[j] == ename && vary_key[j] == "at_s") begin
                    v = (str_find(vary_val[j], "+-") == 0) ? {v, vary_val[j]} : vary_val[j];
                    varied = 1; dline = vary_line[j] + 1000000 * vary_fidx[j]; dword = vary_word[j];
                end
                foreach (vary_name[j]) if (vary_set[j] && vary_name[j] == ename && vary_key[j] == "at_s") begin v = vary_val[j]; varied = 0; end
                nv = number(key, v, varied, dline, dword, ok, ranged); at_time = nv;
                if (ranged) sampled = {sampled, " ", ename, ":at_s=", $sformatf("%0.4g", nv)};
            end
            else if (key == "when") begin
                    p = str_find(v, ">"); op = ">";
                    if (p < 0) begin p = str_find(v, "<"); op = "<"; end
                    var_ = (p > 0) ? v.substr(0, p - 1) : "";
                    if (p <= 0 || !(var_ == "robot_x_m" || var_ == "robot_y_m" || var_ == "robot_heading_deg") || !is_number(v.substr(p + 1, v.len() - 1)))
                        wf_error($sformatf("when=%s: write when=robot_x_m>1.0 (or robot_y_m, robot_heading_deg; > or <)", v));
                    else val = v.substr(p + 1, v.len() - 1).atoreal();
                end
            else if (key == "near") begin nr_name = v; end
            else if (key == "within_m") begin nv = plain_number(key, v); wthn = nv; end
            else if (key == "release") begin act = "release"; target = v; end
            else if (key == "show" || key == "hide") begin act = key; target = v; end
            else if (key == "do") begin if (v == "release") act = "release"; else wf_error($sformatf("do=%s: an event can release a ball or a walker (release=<name>)", v)); end
            else begin wf_error($sformatf("an event line has no \"%s\"; it takes name=, at_s=, when=, near= (within_m=), release=, show= and hide=", key)); end
        end
        if (act == "" || target == "") wf_error("an event line says what happens: release=<name> (a ball or a walker, which then waits for it), show=<name> or hide=<name>");
        if (event_index(ename) >= 0) wf_error($sformatf("two events are called \"%s\"", ename));
        if (at_time < 0.0 && var_ == "" && nr_name == "") wf_error("an event line says when: at_s=4, when=robot_x_m>1.0, or near=<name> within_m=0.5");
        evt_at.push_back(at_time); evt_var.push_back(var_); evt_op.push_back(op); evt_val.push_back(val); evt_near.push_back(nr_name);
        evt_within.push_back(wthn); evt_act.push_back(act); evt_target.push_back(target); evt_done.push_back(0); evt_line.push_back(wf_line);
        evt_name.push_back(ename); evt_fire_t.push_back(-1.0); evt_react.push_back(-1.0);
    endfunction

    // After the file: every name an expect or an event uses is in the world; what an event releases waits for it.
    function automatic void check_goals();
        /*verilator no_inline_task*/
        string names[$]; int k; bit place;
        foreach (ex_kind[e]) begin
            wf_line = ex_line[e];
            if ((ex_kind[e] == "stop" || ex_kind[e] == "contact" || ex_kind[e] == "follow") && find(ex_name[e]) < 0)
                wf_error($sformatf("expect: nothing in the world is called \"%s\"", ex_name[e]));
            if (ex_kind[e] == "contact" && ex_list[e] != "" && !has_gate(ex_list[e]))
                wf_error($sformatf("expect contact=... through=%s: no gate line is called \"%s\"", ex_list[e], ex_list[e]));
            if (ex_kind[e] == "visit" || ex_kind[e] == "avoid") begin
                split_list(ex_list[e], names);
                if (names.size() > 30) wf_error("expect: at most 30 places in one visit= or avoid=");
                foreach (names[j]) begin
                    place = 0; foreach (plname[q]) if (plname[q] == names[j]) place = 1;
                    if (!place && find(names[j]) < 0) wf_error($sformatf("expect %s: nothing in the world (a thing, a bay or a patch) is called \"%s\"", ex_kind[e], names[j]));
                end
            end
        end
        foreach (ex_kind[e]) if (ex_kind[e] == "react" && event_index(ex_name[e]) < 0) begin
            wf_line = ex_line[e]; wf_error($sformatf("expect react_within_s ... after=%s: no event line is called \"%s\" (name= on the event line)", ex_name[e], ex_name[e]));
        end
        foreach (evt_act[e]) begin
            wf_line = evt_line[e]; k = find(evt_target[e]);
            place = 0; foreach (pname[q]) if (pname[q] == evt_target[e]) place = 1;
            if (evt_act[e] == "show" || evt_act[e] == "hide") begin
                if (k < 0 && !place) wf_error($sformatf("event %s=%s: nothing in the world (a thing or a patch) is called that", evt_act[e], evt_target[e]));
                else if (evt_act[e] == "show") set_hidden(evt_target[e], 1);   // hidden until the event
            end
            else if (k < 0) wf_error($sformatf("event: nothing in the world is called \"%s\"", evt_target[e]));
            else if (!(is_walker(k) || (okind[k] == BALL && (olvx[k] != 0.0 || olvy[k] != 0.0 || olvz[k] != 0.0))))
                wf_error($sformatf("event release=%s: only a ball with speed_mps (or up_mps) or a walker can be released", evt_target[e]));
            else begin oheld[k] = 1; ostart[k] = 1.0e30; end                  // it waits for the event
            if (evt_near[e] != "" && find(evt_near[e]) < 0) begin
                place = 0; foreach (plname[q]) if (plname[q] == evt_near[e]) place = 1;
                if (!place) wf_error($sformatf("event near=%s: nothing in the world is called that", evt_near[e]));
            end
        end
    endfunction
    function automatic bit has_gate(input string n);
        foreach (gname[g]) if (gname[g] == n) return 1;
        return 0;
    endfunction

    // The folder a file is in ("" for none), for an include's path.
    function automatic string dir_of(input string f);
        /*verilator no_inline_task*/
        for (int i = f.len() - 1; i >= 0; i--) if (f.getc(i) == "/") return f.substr(0, i);
        return "";
    endfunction

    // One pass over a file and the files it includes (a stack of open files: include works at any depth up to 8).
    function automatic void read_pass(input string file, input int pass);
        /*verilator no_inline_task*/
        int fds[$], lines[$], fis[$];
        string names[$], line, kw, inc;
        int fd, n, eq;
        real v;
        fd = $fopen(file, "r");
        if (fd == 0) begin
            load_errors = 1;
            $display("%s ERROR: cannot open the world file \"%s\" (the path is from the folder you run in)", stamp(), file);
            return;
        end
        if (!fidx_of.exists(file)) begin fidx_of[file] = n_files; n_files++; end
        fds.push_back(fd); names.push_back(file); lines.push_back(0); fis.push_back(fidx_of[file]);
        while (fds.size() > 0) begin
            wf_name = names[names.size() - 1]; wf_fidx = fis[fis.size() - 1];
            if ($fgets(line, fds[fds.size() - 1]) <= 0) begin   // the end of this file: back to the one that included it
                $fclose(fds[fds.size() - 1]);
                wf_line = lines[lines.size() - 1];
                if (rep_pending && pass == 2) begin
                    wf_error("a repeat line at the end of the file: it repeats the line after it"); rep_pending = 0; rep_n = 0;
                end
                void'(fds.pop_back()); void'(names.pop_back()); void'(lines.pop_back()); void'(fis.pop_back());
                continue;
            end
            lines[lines.size() - 1] = lines[lines.size() - 1] + 1;
            wf_line = lines[lines.size() - 1];
            split(line);
            if (toks.size() == 0) continue;
            kw = toks[0].tolower();
            if (kw == "include") begin
                if (rep_pending && pass == 2) begin wf_error("repeat goes on the line before a thing's line, not before an include"); rep_pending = 0; end
                if (toks.size() != 2) begin wf_error("write an include line as: include other.world (one file, its path from this file's folder)"); continue; end
                if (fds.size() >= 8) begin wf_error($sformatf("include %s: files include each other more than 8 deep (does a file include itself?)", toks[1])); continue; end
                inc = (toks[1].getc(0) == "/") ? toks[1] : {dir_of(names[names.size() - 1]), toks[1]};
                fd = $fopen(inc, "r");
                if (fd == 0) begin if (pass == 2) wf_error($sformatf("include %s: cannot open %s", toks[1], inc)); continue; end   // said once
                if (!fidx_of.exists(inc)) begin fidx_of[inc] = n_files; n_files++; end
                fds.push_back(fd); names.push_back(inc); lines.push_back(0); fis.push_back(fidx_of[inc]);
                continue;
            end
            if (kw == "repeat") begin
                if (pass != 2) continue;
                if (rep_pending) wf_error("two repeat lines in a row: a repeat line repeats the one thing's line after it");
                rep_pending = 0; rep_n = 0; rep_dx = 0.0; rep_dy = 0.0; rep_dh = 0.0;
                if (toks.size() < 2 || !is_number(toks[1]) || str_find(toks[1], ".") >= 0 || toks[1].atoi() < 1 || toks[1].atoi() > 1000) begin
                    wf_error("write a repeat line as: repeat N dx_m=.. dy_m=.. (N from 1 to 1000), on the line before the thing to repeat"); continue;
                end
                n = toks[1].atoi();
                for (int i = 2; i < toks.size(); i++) begin
                    eq = str_find(toks[i], "=");
                    if (eq <= 0 || !is_number(toks[i].substr(eq + 1, toks[i].len() - 1))) begin
                        wf_error($sformatf("\"%s\": a repeat line takes dx_m=, dy_m= and dheading_deg= (plain numbers)", toks[i])); continue;
                    end
                    v = toks[i].substr(eq + 1, toks[i].len() - 1).atoreal();
                    case (toks[i].substr(0, eq - 1))
                        "dx_m": rep_dx = v; "dy_m": rep_dy = v; "dheading_deg": rep_dh = v;
                        default: wf_error($sformatf("\"%s\": a repeat line takes dx_m=, dy_m= and dheading_deg=%s", toks[i],
                                                    suggest("repeat", toks[i].substr(0, eq - 1))));
                    endcase
                end
                rep_n = n; rep_pending = 1;
                continue;
            end
            if (kw == "expect" || kw == "event") begin
                if (pass != 2) continue;
                if (rep_pending) begin wf_error($sformatf("repeat goes on the line before a thing's line, not before an %s line", kw)); rep_pending = 0; rep_n = 0; end
                if (kw == "expect") parse_expect(); else parse_event();
                continue;
            end
            if (kw == "set") begin
                if (pass == 1) parse_vary(1);
                else if (rep_pending) begin wf_error("repeat goes on the line before a thing's line, not before a set line"); rep_pending = 0; rep_n = 0; end
                continue;
            end
            if (kw == "vary") begin
                if (pass == 1) parse_vary(0);
                else if (rep_pending) begin wf_error("repeat goes on the line before a thing's line, not before a vary line"); rep_pending = 0; rep_n = 0; end
                continue;
            end
            if (pass != 2) continue;
            if (rep_pending) begin                                // the line to repeat: rep_n copies, each moved on
                rep_pending = 0;
                for (int i = 0; i < rep_n; i++) begin
                    rep_i = i; split(line); parse_line();
                    if (load_errors > 0) break;
                end
                rep_i = 0; rep_n = 0; rep_dx = 0.0; rep_dy = 0.0; rep_dh = 0.0;
            end else parse_line();
        end
    endfunction
endmodule
