# FPGA Vision and Control for a Mobile Robot

A real-time SystemVerilog design for a camera-guided robot on the Terasic DE1-SoC (Intel Cyclone V). The FPGA processes a 320 × 240 grayscale stream, tracks a line and selects branches, then sends wheel-speed commands over UART. Developed by Group 13 for the MTRX3700 major project at the University of Sydney.

Follow one camera frame across the clock boundary and one stop command onto the serial wire in the [firmware design case study](docs/firmware-46-design.md). It includes the three UART timing cases and the FPGA resource budget.

## Architecture

```mermaid
flowchart TD
    Camera[OV7670 RGB565] --> Q[QVGA capture on camera clock]
    Q --> Line[Line features]
    Q --> Mission[Card and fork geometry]
    Q --> Motion[Image motion]
    Q --> Buffer[Dual-clock framebuffer]
    Buffer --> VGA[VGA at 25 MHz]
    Line -->|Line mailbox| Core[Line follower and corner controller at 50 MHz]
    Mission -->|Mission mailbox| Game[Card-guided FSM at 50 MHz]
    Motion -->|Motion mailbox| Debug[JTAG diagnostics]
    Core -->|Baseline wheel pair| Game
    Core --> Select[Command selection and safety inhibit]
    Game --> Select
    Stop[Button or decoded IR stop] --> Select
    Select --> TX[UART JSON transmitter]
    TX --> Nano[Arduino Nano relay]
    Nano --> Chassis[Robot chassis]
    TX -->|Zero packet complete| Meter[Stop latency meter]
    Stop --> Meter
```

The detailed system block diagram identifies clock domains, mailbox widths and signal names. [Open Figure 2 from the team report at full resolution](docs/figures/system-block-diagram.png).

## Vision algorithms and motion control

**Line geometry.** The streaming detector locates the dominant line segment on three horizontal scanlines and reports its centre and validity on each. Their relative positions distinguish a lateral offset from a change in heading. The curve-fitting module also provides a quadratic lookahead estimate: for equally spaced near, middle and far rows, the interpolated target is `(-near + 6 × middle + 3 × far) / 8`, clamped to the image width. [Line detector](rtl/vision/line_detector.sv) · [Curve fit](rtl/vision/curve_fit.sv)

**Differential steering.** The board selects tracking profile 6. In ordinary tracking, the controller multiplies its steering signal by 2.5, limits the correction to the current forward command, then adds it to the left wheel and subtracts it from the right. This gives a forward arc with a tighter radius as the error grows. A large error, a missing near row or a clipped detection reduces the nominal command from 80 to 56. Accepted single-row tracking uses 44. These values are controller command units. [Tracking controller](rtl/top/robot_core.sv) · [Board configuration](board/rtl/robot_board.sv)

**Corners and junctions.** A distant angled segment can be the first sign of a corner. The corner state machine continues following the incoming line until near-row evidence authorizes the turn. During the pivot it commands opposing wheel speeds and watches for line reacquisition. Separate vision modules track branch arms and colour markers for junction decisions. [Corner controller](rtl/top/robot_core.sv) · [Branch tracker](board/rtl/branch_arm_tracker.sv) · [Mission vision](board/rtl/mission_vision.sv)

**Image motion.** A local block matcher compares a reference patch with candidate positions in the next frame, summing absolute pixel differences at each displacement. The lowest-cost candidate gives an image-plane shift. Match quality and frame continuity gate which estimates are accumulated. [Block matcher](rtl/vision/image_translation_sad.sv) · [Motion result logic](rtl/vision/motion_result.sv)

## Firmware 46 · Emergency-stop instrumentation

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
