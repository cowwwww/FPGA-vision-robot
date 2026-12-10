# OWNERS — Group 13

Every source file in this submission, its owner (contributor) and its origin (R8). Each owner
answers the Q&A for the files listed under their SID and for those files' interfaces.

Members: Contributor A, Contributor B, Contributor C.

Origin terms:

* **New** — written for this project by the group. Development used AI coding
  assistants (see the AI statement submitted with the report); the owner has
  reviewed, tested and is responsible for every line.
* **Adapted** — derived from the named source with the stated changes.
* **Staff** — provided by the course teaching staff and used unchanged.

## Module and testbench per member (R8)

| Contributor | Synthesisable module (new or adapted) | Testbench |
|---|---|---|
| Contributor A | `rtl/vision/line_detector.sv` | `board/tb/test_robust_line.cpp`, `board/tb/test_white_line.cpp` |
| Contributor B | `rtl/vision/image_translation_sad.sv` | `tb/test_image_translation.cpp` |
| Contributor C | `rtl/navigation/navigation_fsm.sv` | `board/tb/test_continuity.cpp` |

## Contributor A — line detection, curve fitting, steering mix, golden model

| File | Origin |
|---|---|
| `rtl/vision/line_detector.sv` | New. Three-row streaming detector: plain and robust (adaptive-threshold, run-closure) paths; frame-grab state outputs |
| `rtl/vision/curve_fit.sv` | New. Quadratic interpolation through three row centroids |
| `rtl/vision/hdiff.sv` | Staff: MTRX3700 Lesson 5 `hdiff.sv`, unchanged except the timescale directive removed |
| `rtl/common/unsigned_divider.sv` | New. Iterative restoring divider for row centroids |
| `rtl/motor/motion_control.sv` | New. Signed, saturated wheel-speed mixing from the steering error |
| `models/line_reference.py` | New. Reference model of the plain detector |
| `tools/framegrab_golden.py` | New. Golden model of `line_detector.sv` for frame grabs; dump decoder |
| `tools/generate_vectors.py` | New. Synthetic detector test vectors |
| `tools/compare_replay.py` | New. Pixel/reference/RTL replay comparison |
| `tools/test_replay.py` | New. Positive and negative tests of the replay comparison |
| `tb/verification_top.sv` | New. Reduced-size module and system test fixture |
| `tb/test_main.cpp` | New. Module tests (vision, divider, curve, motor, UART, safety, distance, capture, display) and reduced-size system test |
| `tools/run_tests.py` | New. Build, regression and deliberately-broken-module runner |
| `board/tb/robust_line_top.sv` | New. Robust detector test fixture (board parameters) |
| `board/tb/test_robust_line.cpp` | New. Robust detection, SW0 bypass and recovery tests |
| `board/tb/test_white_line.cpp` | New. Bright/dark line threshold tests of `line_detector` |

## Contributor B — image shift, camera capture and display, frame grab

| File | Origin |
|---|---|
| `rtl/vision/image_translation_sad.sv` | New. Local image-shift search by sum of absolute differences |
| `rtl/vision/camera_motion.sv` | New. Consecutive-frame region capture feeding the shift search |
| `rtl/vision/motion_result.sv` | New. Shift accumulation, quality rejection and frame continuity |
| `rtl/camera/camera_byte_capture.sv` | New. Camera byte assembly, grey conversion and frame validation |
| `board/rtl/camera_to_qvga.sv` | New. Pin registers, 640x480 to 320x240 decimation, frame-start pulse |
| `board/rtl/frame_snap_qvga.sv` | Adapted from the course Frame Grab V2026.1 `frame_snap.sv`: input is the 320x240 grey stream the detector uses; memory format, steps and CRC unchanged |
| `rtl/vision/video_framebuffer.sv` | New. Dual-clock frame buffer with bank handshake |
| `rtl/vision/vga_scanout.sv` | New. 640x480 VGA timing and scan-out |
| `rtl/vision/debug_overlay.sv` | New. Detection markers for the debug display |
| `rtl/top/camera_debug_display.sv` | New. Frame buffer and VGA display wrapper |
| `rtl/top/robot_camera_system.sv` | New. Capture and control wrapper (system test) |
| `rtl/top/robot_system.sv` | New. Capture, control and display integration (full-size system test) |
| `tb/test_image_translation.cpp` | New. Exhaustive shift tests against an independent SAD oracle |
| `tb/test_camera_motion.cpp` | New. Continuous-capture shift tests |
| `tb/test_motion_result.cpp` | New. Accumulation and continuity tests |
| `tb/test_full_size.cpp` | New. Full-size 320x240 system simulation |
| `tools/compare_motion_replay.py` | New. Image-shift replay comparison |
| `tools/test_motion_replay.py` | New. Tests of the image-shift replay comparison |
| `board/tb/snap_chain_top.sv` | New. Frame-grab chain fixture: camera bytes to snapshot memory |
| `board/tb/test_snap_chain.cpp` | New. Frame-grab chain bench (five scenes) |
| `board/tb/test_snap_replay.cpp` | New. RTL replay of a frame grab with the board's adaptive state |

## Contributor C — navigation, obstacle and safety, chassis link, board integration

| File | Origin |
|---|---|
| `rtl/navigation/navigation_fsm.sv` | New. Line/obstacle/stop arbitration, recovery, dropout hold, bypass selection |
| `rtl/navigation/distance_guard.sv` | New. Range validity, staleness and stop/clear hysteresis |
| `rtl/safety/safety_stop.sv` | New. Latched stop and release |
| `rtl/top/robot_core.sv` | New. Detector, curve fit, guards, navigation and CDC integration; frame-grab result words |
| `rtl/reuse/reset_sync.sv` | Adapted from Assignment 2 (Shine and Sing V9x) `reset_sync.sv`: Quartus synchroniser attributes added |
| `rtl/reuse/cdc_mailbox.sv` | Adapted from Assignment 2 (Shine and Sing V9x) `cdc_mailbox.sv`: Quartus synchroniser attributes added |
| `board/rtl/robot_board.sv` | New. DE1-SoC top level: clocks, pins, switches, keys, LEDs, HEX pages, sensors, chassis, frame grab |
| `board/rtl/command_distance.sv` | New. Path length estimated from the transmitted wheel speeds |
| `board/rtl/chassis_json_tx.sv` | New. UGV02 JSON command formatting, 50 ms resend, stop priority |
| `rtl/motor/uart_tx.sv` | New. 8N1 UART transmitter |
| `tb/mock_motor_packet.sv` | New. Test-only motor packet fixture (not the chassis protocol) |
| `board/tb/board_adapters_top.sv` | New. Board adapter test fixture |
| `board/tb/test_board.cpp` | New. Camera conversion, chassis JSON, speed scaling and stop timing tests |
| `board/quartus/robot_board.qpf` | New. Quartus project |
| `board/quartus/robot_board.qsf` | New. Generated by `board/tools/generate_project.py` from the course pin table |
| `board/quartus/robot_board.sdc` | New. Timing constraints (clocks, camera input delays, CDC exceptions, JTAG clock) |
| `board/tools/generate_project.py` | New. Generates the `.qsf` from the course pin assignments |
| `board/tb/test_continuity.cpp` | New. Dropout hold, timeouts, safety overrides and bypass tests |
| `board/tb/test_command_distance.cpp` | New. Distance estimate tests |
| `board/tools/run_surface_checks.py` | New. Board-level, bypass, golden-model and frame-grab regression |
| `board/tools/run_surface_checks_win.py` | New. Windows development version of the above |
| `run_all_tests.sh` | New. Runs every automated test |

## Staff-provided files (unchanged)

| Path | Origin |
|---|---|
| `vendor/course_hwtest/` | MTRX3700 Major Project Resources hardware test (camera, sonar, IR, PLL, VGA). Used in this design: `camera/rtl/video_pll.sv`, `clock_divider.sv`, `ov7670_config.sv`, `i2c_master.sv`, `sonar/rtl/sonar_pll.sv`, `sonar_range.sv`, `ir/rtl/nec_decoder.sv`. Hashes in `vendor/COURSE_SOURCE_HASHES.json` |
| `vendor/course_framegrab/` | MTRX3700 Major Project Resources Frame Grab V2026.1: `rtl/frame_snap.sv` (reference for the adapted module), `rtl/snapshot_ram.sv`, `rtl/snapshot_probes.sv`, `tcl/grab_jtag.tcl`, `tools/grab.py`, `tools/jtag_export.py` |
| `board/pins/DE1-SoC-pinAssignments.csv` | Course DE1-SoC pin assignment table (data) |

Data files in `replay/` are generated test fixtures or recordings, not source code.
