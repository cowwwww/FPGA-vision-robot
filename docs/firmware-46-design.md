# From camera pixels to a verified stop command

Firmware 46 connects two time scales on the DE1-SoC. The OV7670 delivers bytes on its pixel clock, while the robot controller makes decisions on a 50 MHz clock. Two implementation details determine what the robot can infer from a frame and what the team can measure at the chassis interface.

[![Figure 2 from the team report showing board subsystems and clock crossings](figures/system-block-diagram.png)](figures/system-block-diagram.pdf)

*Figure 2 from the team report. Open the image to inspect individual signal names and bus widths.*

## How one camera frame becomes a steering input

The input adapter registers the camera data and sync pins on the rising pixel-clock edge. It assembles each pair of bytes into a 640 × 480 RGB565 pixel stream and retains pixels whose horizontal and vertical coordinates are both odd. Shifting those coordinates right by one maps the retained pixels onto a 320 × 240 grid. A complete frame therefore supplies 76,800 pixel samples to downstream logic. The capture path exposes grayscale for line geometry and RGB565 for colour processing. This sampling rule reduces downstream pixel traffic fourfold while retaining the original camera interface. [Camera adapter](../board/rtl/camera_to_qvga.sv)

The line detector produces a frame-level record containing row centres, left and right edges, pixel counts, clipping flags, validity flags and a frame ID. A steering correction needs the centre and its validity to describe the same observation. The camera domain therefore holds the entire payload stable and toggles a request bit. The control domain synchronizes the request through two registers, captures the payload and returns an acknowledgement. The source accepts another record once that acknowledgement crosses back. If a new record arrives while the mailbox is busy, a latched overrun propagates to the control domain and inhibits motor output. [Mailbox handshake](../rtl/reuse/cdc_mailbox.sv) · [Feature packing and motor inhibit](../rtl/top/robot_core.sv)

## Frame capture and display

The grayscale frame buffer holds two 320 × 240 banks in FPGA block RAM, requiring 1,228,800 data bits. Capture writes one bank while VGA reads the other. The display switches banks during vertical blanking, so one scanout uses a single camera frame. If a completed bank is still waiting for display, the buffer drops an incoming frame as a unit. The camera continues streaming to the vision logic. [Dual-clock frame buffer](../rtl/vision/video_framebuffer.sv)

For board debugging, the JTAG snapshot path captures the same odd-row, odd-column samples that feed line detection. It packs two grayscale pixels per 16-bit word, with the left pixel in the high byte. Preserving the course frame-grabber layout lets the host reuse its existing readout tools and compare detector features against the actual input image. [Snapshot adapter](../board/rtl/frame_snap_qvga.sv) · [Host reference model](../tools/framegrab_golden.py)

## Recognising cards and connected forks

The board feeds RGB565 pixels to a pipelined colour classifier. It compares five-bit channel values, finds their maximum and minimum, and uses their difference as chroma. Integer cross-products implement HSV hue-sector and saturation tests without a division per pixel. Brightness and chroma gates suppress weak colour evidence before the mission logic acts on a cue. [Pixel classifier](../board/rtl/marker_pixels.sv) · [Board configuration](../board/rtl/robot_board.sv)

A colour cue gives the desired direction, but a bright strip on that side might belong to a disconnected piece of tape. The fork detector samples every eighth row from y = 8 through 224. Each of the 28 rows has its own brightness threshold, derived from the local peak and intensity range. For two candidate runs per row it retains start, end and length, costing **28 × 2 × 3 × 9 = 1,512 bits** for run descriptors alone. A bounded sequential search follows the two arms toward a merge and requires two connected trunk rows. A missing sampled row breaks the proof. This choice can reject an occluded branch, but it prevents parallel strips from authorizing a turn. [Fork detector](../board/rtl/fork_path45.sv) · [Recorded-fork test](../board/tb/test_fork45_capture.sv) · [Straight-tape test](../board/tb/test_fork45_straight.sv)

## Verification from pixels to wheel commands

| Experiment | What the team observed |
| --- | --- |
| Recorded-image replay | Two recorded scenes, each shifted by five known offsets, produced ten RTL/reference comparisons. All agreed on displacement, best and runner-up SAD scores, contrast, boundary status and acceptance. |
| Ambiguous motion | On the fork image at (+3, −2) pixels, the best SAD was 0 and the runner-up was 986, above the required gap of 512. A shift of (+11, 0) hit the search boundary and was rejected. The straight-tape patch had contrast 27 against a minimum of 32, so all five shifts were rejected. |
| Closed signal path in simulation | In the reduced-size fixture, three centred frames produced wheel commands (96, 96). Right and left offsets produced (100, 92) and (92, 100). This checks the steering sign through camera capture, clock crossing and command generation. |
| Regression sensitivity | The reported Verilator 5.052 regression exercised 32,768 curve inputs and 25 camera shifts. A deliberately faulty motor mixer drove the inhibited left output to 1. The safety assertion detected it while the original RTL passed. |

The replay shifts are known, synthetic displacements applied to recorded pixels. This diagnostic measures image-plane motion; converting it to physical travel requires calibration. The reduced-size integration fixture uses a simulation packet format. A separate transport bench decodes the board's JSON commands on the UART wire. [Motion testbench](../tb/test_camera_motion.cpp) · [System tests](../tb/test_main.cpp) · [Fault-injection runner](../tools/run_tests.py) · [Board transport test](../board/tb/test_stop_latency_transport.sv)

![Recorded QVGA frames showing a connected fork and straight tape](figures/fork-and-straight.png)

*Figure 4 from the team report. These recorded scenes were used for camera-motion replay and confidence testing.*

## Card-guided mission state machine

The line follower continuously supplies a baseline wheel pair. With SW8 enabled and SW0 off, the board selects the mission controller, which uses that baseline during ordinary following and takes control of steering at a selected fork. The final transport inhibit applies to either command source. [Board integration](../board/rtl/robot_board.sv)

[![Figure 3 showing ordinary line-following and card-guided navigation state machines](figures/navigation-fsms.png)](figures/navigation-fsms.pdf)

*Figure 3 from the team report. The upper panel covers ordinary line following and safety. The lower panel shows card-guided branch selection and recovery.*

Two global transitions sit above the tracking states. A green stop marker enters **GOAL**. A mission fault in an active state enters **FAIL**. Reset returns the controller to **IDLE**. The RTL calls the goal input `red` for historical reasons. The board connects it to the qualified stop-marker signal.

During a guided turn, arc, pivot and brake phases let the robot settle before handing steering back. If guidance is absent for 1.4 s or the manoeuvre reaches its 8 s deadline, **RECOVER** retains the branch choice and waits for five consecutive qualifying outgoing-line frames. This prevents a single glimpse of the incoming stem from cancelling a committed turn. [Mission RTL](../board/rtl/explorer.sv) · [Deadline handoff test](../board/tb/test_final_deadline_handoff.sv)

## How a stop is timed at the serial interface

A stop request can arrive while the UART is already sending a wheel command. Measuring only the cycle when the controller sets its wheel commands to zero would omit the remaining transmission time. The instrument instead timestamps the synchronized button or decoded IR event and waits for the transmitter to report completion of a zero-speed packet. At 50 MHz each tick represents 20 ns. [Latency meter](../board/rtl/stop_latency_meter.sv) · [Chassis transmitter](../board/rtl/chassis_json_tx.sv)

The transport testbench independently decodes the TX waveform at 434 clocks per bit, checks the start and stop bits, and reconstructs the newline-terminated JSON command. It requires the meter endpoint to fall within three clocks of the decoded final stop bit. It also checks that both commanded wheel speeds are zero and that the stop latch remains asserted. This exercises the command path from the event through serialization. [Transport testbench](../board/tb/test_stop_latency_transport.sv)

| Stop request placement in simulation | Trials | Clock cycles | Elapsed time |
| --- | ---: | ---: | ---: |
| After a nonzero packet completed, with the transmitter idle | 4 | 91,173 | 1.823460 ms |
| Early in the next packet, after one character time | 4 | 186,684 | 3.733680 ms |
| Later in that packet, after sixteen character times | 4 | 121,584 | 2.431680 ms |

Each placement was exercised twice per input source. The longest observed delay occurred early in an in-flight packet, when most of its transmission remained. These deterministic cases characterize sensitivity to packet phase. The archived build record contains zero physical trials. The final project report (Table 1, T4) separately records five physical IR1 trials at 1.824 ms each, measured from the decoded stop event through zero-command transmission. KEY1 hardware latency and mechanical braking time were not measured in T4. [Trial log](validation/test_stop_latency_transport.txt) · [Release record](../validation_final/release_result.json)

## FPGA implementation cost

Quartus fitted the complete board design to a Cyclone V 5CSEMA5F31C6 using 22,916 of 32,070 ALMs, 279 of 397 RAM blocks and 65 of 87 DSP blocks. The minimum recorded timing slack was +0.082 ns across 96 timing checks. These figures describe the integrated image, including vision, control and diagnostics. Estimating the incremental cost of the latency meter would require a comparable build with the meter disabled. [Fitter summary](validation/robot_board.fit.summary) · [Timing result](../validation_final/release_result.json)

The final report gives control and camera setup slack of +4.027 ns and +3.661 ns respectively at the slow 85 °C corner. The smaller +0.082 ns margin came from an SCCB hold check at the fast 0 °C corner. At an assumed 30 frames/s, frame arrival and the 20 ms command scheduler alone can contribute up to about 53.3 ms of phase delay. This partial budget excludes feature processing, clock crossing and serialization. The project measured the separate stop-command path directly. [Board timing constraints](../board/quartus/robot_board.sdc)
