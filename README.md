# FPGA Vision and Control for a Mobile Robot

A real-time SystemVerilog design for a camera-guided robot on the Terasic DE1-SoC (Intel Cyclone V). The FPGA processes a 320 × 240 grayscale stream, tracks a line and selects branches, then sends wheel-speed commands over UART. Developed by Group 13 for the MTRX3700 major project at the University of Sydney.

## Architecture

```mermaid
flowchart LR
    Camera[OV7670 camera] --> Capture[QVGA capture]
    Capture --> Vision[Line and marker detection]
    Capture --> VGA[VGA display]
    Capture --> Motion[Image-shift estimation]
    Vision --> Navigation[Steering and branch selection]
    Navigation --> Control[Wheel-speed control]
    Stop[Pushbutton or decoded IR] --> Control
    Control --> UART[UART chassis commands]
    Stop --> Meter[Stop latency meter]
    UART -->|Zero-speed packet completed| Meter
    Meter --> Display[Seven-segment display and JTAG]
```

- [Line detection](rtl/vision/line_detector.sv) extracts three row centroids. [Curve fitting](rtl/vision/curve_fit.sv) estimates the path for lookahead steering.
- [Branch tracking](board/rtl/branch_arm_tracker.sv) and [mission vision](board/rtl/mission_vision.sv) process junctions and colour markers. [Image motion estimation](rtl/vision/image_translation_sad.sv) uses sum of absolute differences to estimate local image shift.
- The [board top level](board/rtl/robot_board.sv) connects the camera, VGA, IR, diagnostics and [UART chassis transport](board/rtl/chassis_json_tx.sv).

## Firmware 46 · Emergency-stop instrumentation

The [latency meter](board/rtl/stop_latency_meter.sv) counts 50 MHz cycles from a synchronized KEY1 press or decoded IR1 event to completion of a zero-speed UART packet. The seven-segment display shows the latest latency, the maximum and the number of valid trials. A trial requires a fresh stop event while control is enabled and the latest completed command is nonzero.

| Validation | Recorded result |
| --- | --- |
| ModelSim | Three targeted testbenches passed. The transport bench independently decoded the UART waveform across 12 simulated trials and measured 1.823–3.734 ms. |
| Quartus Prime Lite 18.1 | Compilation succeeded. Minimum reported timing slack was +0.082 ns across 96 checks, with 22,916 of 32,070 ALMs used (71%). |
| Physical board | The release record reports successful programming and zero physical stop-latency trials. |

The latency metric covers FPGA processing and UART transmission. IR transmission and decoding before the event, and mechanical braking after the command, are outside its scope. See the [release record](validation_final/release_result.json), [validation excerpts](docs/validation/) and [board test procedure in Chinese](STOP_TEST_ZH.txt).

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
