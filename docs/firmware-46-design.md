# From camera pixels to a verified stop command

Firmware 46 connects two time scales on the DE1-SoC. The OV7670 delivers bytes on its pixel clock, while the robot controller makes decisions on a 50 MHz clock. Two implementation details determine what the robot can infer from a frame and what the team can measure at the chassis interface.

[![Figure 2 from the team report showing board subsystems and clock crossings](figures/system-block-diagram.png)](figures/system-block-diagram.pdf)

*Figure 2 from the team report. Open the image to inspect individual signal names and bus widths.*

## How one camera frame becomes a steering input

The input adapter registers the camera data and sync pins on the rising pixel-clock edge. It assembles each pair of bytes into a 640 × 480 RGB565 pixel stream and retains pixels whose horizontal and vertical coordinates are both odd. Shifting those coordinates right by one maps the retained pixels onto a 320 × 240 grid. A complete frame therefore supplies 76,800 pixel samples to downstream logic. The capture path exposes grayscale for line geometry and RGB565 for colour processing. This sampling rule reduces downstream pixel traffic fourfold while retaining the original camera interface. [Camera adapter](../board/rtl/camera_to_qvga.sv)

The line detector produces a frame-level record containing row centres, left and right edges, pixel counts, clipping flags, validity flags and a frame ID. A steering correction needs the centre and its validity to describe the same observation. The camera domain therefore holds the entire payload stable and toggles a request bit. The control domain synchronizes the request through two registers, captures the payload and returns an acknowledgement. The source accepts another record once that acknowledgement crosses back. If a new record arrives while the mailbox is busy, a latched overrun propagates to the control domain and inhibits motor output. [Mailbox handshake](../rtl/reuse/cdc_mailbox.sv) · [Feature packing and motor inhibit](../rtl/top/robot_core.sv)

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
