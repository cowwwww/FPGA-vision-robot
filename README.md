# FPGA Vision and Control for a Mobile Robot

A camera-guided mobile robot follows white tape and uses coloured cards to navigate junctions. Blue requests a left turn, red requests a right turn and green requests a stop. An OV7670 camera streams pixels to SystemVerilog logic on a Terasic DE1-SoC (Intel Cyclone V). The FPGA finds the tape, selects the branch and computes wheel speeds. An Arduino Nano relays the commands to the chassis.

Qianhui (Helen) Cao led Group 13 and carried out most of the implementation for this University of Sydney MTRX3700 project. On the physical course it took **both requested exits in at least five runs**. Across three green-card trials it travelled **17–25 mm from recognition to rest**. A separate board test measured **1.824 ms** from a decoded infrared stop event to completion of the zero-speed UART packet in each of five trials. [Track measurements](#track-performance) · [Stop-command measurements](#stop-command-latency) · [Team contributions](OWNERS.md)

[![Robot overview showing the camera, FPGA and chassis command path](docs/figures/robot-overview.png)](docs/figures/robot-overview.pdf)

The detailed system block diagram identifies clock domains, mailbox widths and signal names. [Open Figure 2 from the team report at full resolution](docs/figures/system-block-diagram.pdf).

## Engineering highlights

The FPGA processes the live camera stream along three paths. The line follower uses three scanlines to steer. The mission controller examines 28 rows to verify that a requested branch joins the current path. A third path estimates local image motion for diagnostics. [Board integration](board/rtl/robot_board.sv)

| Subsystem | What runs on the board |
| --- | --- |
| Colour and fork detection | Integer hue-sector and chroma tests classify RGB565 pixels. Per-row thresholds isolate bright tape runs, and a bounded search traces two arms to a common trunk. [Colour classifier](board/rtl/marker_pixels.sv) · [Fork detector](board/rtl/fork_path45.sv) |
| Steering and recovery | A signed steering correction sets the difference between left and right wheel commands. A separate state machine retains the selected branch through a turn and checks consecutive outgoing-line observations before recovery. [Tracking controller](rtl/top/robot_core.sv) · [Mission state machine](board/rtl/explorer.sv) |
| Camera, display and diagnostics | A request/acknowledge handshake transfers coherent frame features into the 50 MHz control domain. Two grayscale RAM banks allow capture and VGA scanout on independent clocks. JTAG snapshots expose the pixels used by the detector for host-side replay. [Clock crossing](rtl/reuse/cdc_mailbox.sv) · [Frame buffer](rtl/vision/video_framebuffer.sv) · [Capture adapter](board/rtl/frame_snap_qvga.sv) |
| Chassis interface | The transmitter serializes signed wheel commands into JSON. A passive counter measures the time from a decoded stop event to completion of the zero-speed packet. [UART transport](board/rtl/chassis_json_tx.sv) · [Latency meter](board/rtl/stop_latency_meter.sv) |

## Vision algorithms and motion control

**Line geometry.** The streaming detector locates the dominant line segment on three horizontal scanlines and reports its centre and validity on each. Their relative positions distinguish a lateral offset from a change in heading. The curve-fitting module also provides a quadratic lookahead estimate: for equally spaced near, middle and far rows, the interpolated target is `(-near + 6 × middle + 3 × far) / 8`, clamped to the image width. [Line detector](rtl/vision/line_detector.sv) · [Curve fit](rtl/vision/curve_fit.sv)

**Differential steering.** The board selects tracking profile 6. In ordinary tracking, the controller multiplies its steering signal by 2.5, limits the correction to the current forward command, then adds it to the left wheel and subtracts it from the right. This gives a forward arc with a tighter radius as the error grows. A large error, a missing near row or a clipped detection reduces the nominal command from 80 to 56. Accepted single-row tracking uses 44. These values are controller command units. [Tracking controller](rtl/top/robot_core.sv) · [Board configuration](board/rtl/robot_board.sv)

**Corners and junctions.** A distant angled segment can be the first sign of a corner. The corner state machine continues following the incoming line until near-row evidence authorizes the turn. During the pivot it commands opposing wheel speeds and watches for line reacquisition. Separate vision modules track branch arms and colour markers for junction decisions. [Corner controller](rtl/top/robot_core.sv) · [Branch tracker](board/rtl/branch_arm_tracker.sv) · [Mission vision](board/rtl/mission_vision.sv)

**Image motion.** The board compares a 16 × 16 reference patch with a ±11-pixel search radius in the next frame. Across both axes this gives 529 candidate offsets and 135,424 absolute pixel differences per full search. The RTL reads reference and search windows from on-chip RAM and accumulates the sum of absolute differences (SAD) sequentially. The lowest-cost candidate gives an image-plane shift. Match quality and frame continuity gate which estimates are accumulated. [Block matcher](rtl/vision/image_translation_sad.sv) · [Motion result logic](rtl/vision/motion_result.sv)

## Stop-command latency

The [latency meter](board/rtl/stop_latency_meter.sv) counts 50 MHz cycles from a synchronized KEY1 press or decoded IR1 event to completion of a zero-speed UART packet. The seven-segment display shows the latest latency, the maximum and the number of valid trials. A trial requires a fresh stop event while control is enabled and the latest completed command is nonzero.

| Validation | Recorded result |
| --- | --- |
| ModelSim | Three targeted testbenches passed. The transport bench independently decoded the UART waveform across 12 simulated trials and measured 1.823–3.734 ms. |
| Quartus Prime Lite 18.1 | Compilation succeeded. Minimum reported timing slack was +0.082 ns across 96 checks, with 22,916 of 32,070 ALMs used (71%). |
| Physical board | The project report records 1.824 ms in each of five IR1 stop-command trials. Physical KEY1 latency was not measured. |

The latency metric covers FPGA processing and UART transmission. IR transmission and decoding before the event, and mechanical braking after the command, are outside its scope. See the [release record](validation_final/release_result.json), [validation excerpts](docs/validation/) and [board test procedure in Chinese](STOP_TEST_ZH.txt).

## Track performance

The team recorded these trials in Table 1 of its final project report.

| Task | Physical result |
| --- | --- |
| 90° corner | Heading error measured 10 cm after the turn was 14°, 12° and 15°. All three runs met the 15° threshold. |
| Two signed forks | Card-guided mode selected both correct exits in at least five runs. The SW0 bypass comparison scored 0/2. |
| Green-card stop | Travel from recognition to rest was 20, 25 and 17 mm across three runs. |

The [mission state diagram](docs/firmware-46-design.md#card-guided-mission-state-machine) shows when the robot commits to a branch and how it resumes line following.

## Build and verify

**Board build (Windows).** Install Quartus Prime Lite 18.1 with Cyclone V support. From the repository root, run the command below. Supply `-QuartusRoot` for a custom installation.

```powershell
powershell -File build_board.ps1
```

The script checks timing slack and generates `board/quartus/output_files/robot_board.sof`. The [archived build-input hashes](validation_final/build_input_sha256.json) identify the files used for the recorded result.

**Firmware 46 simulation (Windows).** Install Python 3 and ModelSim Intel FPGA Starter Edition. Use `--modelsim` to specify a custom folder containing `vlog.exe` and `vsim.exe`.

```powershell
python board/tools/run_final_checks.py --tops test_stop_latency_meter test_stop_latency_display test_stop_latency_transport --label stop46-local
```

**RTL regression (Linux).** Use Verilator 5.050 or 5.052, a C++17 compiler, Make and Python 3.

```bash
bash run_all_tests.sh
```

## Repository guide

| Path | Contents |
| --- | --- |
| [rtl/](rtl/) | Camera capture, vision, navigation, control, UART and VGA logic |
| [board/](board/) | DE1-SoC integration, Quartus constraints, hardware tools and testbenches |
| [tb/](tb/) and [models/](models/) | RTL testbenches and Python reference model |
| [replay/](replay/) and [sim/](sim/) | Synthetic fixtures and simulation tools |
| [vendor/](vendor/) | Course-provided dependencies and source hashes |

See [contributors and source attribution](OWNERS.md) for module responsibilities, course-supplied RTL and AI-assisted development. The [previous project overview](https://github.com/cowwwww/MTRX3700_Assignment3_Group13/blob/a5b623ee7b6904f92ac588cb2646bd8d90a9af00/README.md) documents earlier milestones.
