// Adapted from the course Frame Grab V2026.1 rtl/frame_snap.sv (MTRX3700 Major
// Project Resources 1.3; original kept unchanged in vendor/course_framegrab/rtl).
// Changes, and nothing else:
//   * Input is the QVGA stream the line detector itself sees (camera_to_qvga:
//     odd raw x/y, 320 x 240, x 0..319, y 0..239), so every valid pixel is kept.
//   * Input is that stream's 8-bit grey, stored directly: the official MODE 2
//     recomputes grey from RGB565 at even raw pixels, which is not the pixel set
//     line_detector uses. The memory layout is MODE 2's (format 2, two pixels a
//     word, left pixel in the high byte), so tcl/grab_jtag.tcl and tools/grab.py
//     read it unchanged.
//   * No camera_pkg import (no RGB565 conversion is needed).
// The trigger, capture, results, header, CRC and PC-request steps are the original's.
// See the original for the full description of THE MEMORY and THE STEPS.
module frame_snap_qvga #(
    parameter int    N_RESULTS  = 8,
    parameter string PROBE_NAME = "GCTL"
) (
    input  logic                    pclk,
    input  logic                    reset,         // synchronous to pclk, active high
    input  logic                    frame_start,   // a pulse between frames, before the first pixel
    input  logic                    px_valid,
    input  logic [7:0]              grey,
    input  logic [8:0]              x,             // 0..319
    input  logic [7:0]              y,             // 0..239
    input  logic [32*N_RESULTS-1:0] results,       // word 0 in the top bits
    input  logic                    trigger,       // rising edge asks for a snapshot (asynchronous)
    output logic                    busy,
    output logic                    ready
);
    localparam int MODE      = 2;                  // reported to the PC through the probes
    localparam int W         = 320;
    localparam int H         = 240;
    localparam int FORMAT    = 2;
    localparam int ROW_WORDS = W / 2;
    localparam int PIX0      = 7 + 2 * N_RESULTS;
    localparam int CRC_ADDR  = PIX0 + ROW_WORDS * H;
    localparam int DEPTH     = CRC_ADDR + 1;
    localparam int AW        = $clog2(DEPTH);
    localparam logic [16*7-1:0] HEADER = {16'h4752, 16'h4142, 16'd1, 16'(W), 16'(H), 16'(FORMAT), 16'(N_RESULTS)};

    function automatic logic [15:0] crc16_ccitt(input logic [15:0] c, input logic [7:0] b);
        logic [15:0] r;
        r = c ^ {b, 8'h00};
        for (int k = 0; k < 8; k++) r = r[15] ? ({r[14:0], 1'b0} ^ 16'h1021) : {r[14:0], 1'b0};
        return r;
    endfunction

    logic          ram_we;
    logic [AW-1:0] ram_addr;
    logic [15:0]   ram_data, ram_q;
    snapshot_ram #(.WIDTH(16), .DEPTH(DEPTH), .AW(AW), .HINT("ENABLE_RUNTIME_MOD=YES,INSTANCE_NAME=GRAB")) ram_u (
        .clk(pclk), .we(ram_we), .addr(ram_addr), .data(ram_data), .q(ram_q));

    logic [15:0] count = '0;
    logic        pc_req, pc_ack = 1'b0;
    snapshot_probes #(.ID(PROBE_NAME), .SW(1), .PW(21)) probes_u (
        .clk(pclk), .probe({count, pc_ack, busy, ready, 2'(MODE)}), .source(pc_req));

    logic [2:0] key_s = 3'b000;
    always_ff @(posedge pclk) key_s <= {key_s[1:0], trigger};
    wire key_edge = key_s[1] & ~key_s[2];

    // Every valid QVGA pixel is kept (adapted: the original keeps even raw pixels).
    logic       kept;
    logic [8:0] u;
    logic [7:0] v;
    logic [7:0] grey_left = '0;
    always_comb begin
        u    = x;
        v    = y;
        kept = px_valid && (int'(u) < W) && (int'(v) < H);
    end

    enum logic [2:0] {S_IDLE, S_ARMED, S_CAPTURE, S_RESULTS, S_HEAD, S_CRC, S_CRC_WRITE} state = S_IDLE;
    logic [AW-1:0]           i = '0;
    logic                    folding = 1'b0;
    logic [15:0]             crc = 16'hFFFF;
    logic [32*N_RESULTS-1:0] results_q = '0;
    logic [16*PIX0-1:0]      head;
    assign head = {HEADER, results_q};
    logic                    ready_q = 1'b0;

    always_ff @(posedge pclk) begin
        if (reset) begin
            state <= S_IDLE;
            ready_q <= 1'b0;
            pc_ack <= pc_req;
        end else begin
            case (state)
                S_IDLE:      if (key_edge || pc_req != pc_ack) begin
                                 pc_ack <= pc_req;
                                 ready_q <= 1'b0;
                                 state  <= S_ARMED;
                             end
                S_ARMED:     if (frame_start) state <= S_CAPTURE;
                S_CAPTURE:   begin
                                 if (kept && !u[0]) grey_left <= grey;
                                 if (frame_start) state <= S_RESULTS;
                             end
                S_RESULTS:   if (px_valid) begin
                                 results_q <= results;
                                 i <= '0;
                                 state <= S_HEAD;
                             end
                S_HEAD:      if (i == AW'(PIX0 - 1)) begin i <= '0; folding <= 1'b0; crc <= 16'hFFFF; state <= S_CRC; end
                             else i <= i + 1'b1;
                S_CRC:       begin
                                 if (folding) crc <= crc16_ccitt(crc16_ccitt(crc, ram_q[15:8]), ram_q[7:0]);
                                 if (i == AW'(CRC_ADDR)) state <= S_CRC_WRITE;
                                 else begin i <= i + 1'b1; folding <= 1'b1; end
                             end
                S_CRC_WRITE: begin ready_q <= 1'b1; count <= count + 1'b1; state <= S_IDLE; end
                default:     state <= S_IDLE;
            endcase
        end
    end
    assign busy  = (state != S_IDLE);
    assign ready = ready_q;

    always_comb begin
        ram_we   = 1'b0;
        ram_addr = '0;
        ram_data = {grey_left, grey};
        case (state)
            S_CAPTURE:   begin
                             ram_we   = kept && u[0];
                             ram_addr = AW'(PIX0 + int'(v) * ROW_WORDS + int'(u[8:1]));
                             ram_data = {grey_left, grey};
                         end
            S_HEAD:      begin ram_we = 1'b1; ram_addr = i; ram_data = head[16 * (PIX0 - 1 - int'(i)) +: 16]; end
            S_CRC:       ram_addr = i;
            S_CRC_WRITE: begin ram_we = 1'b1; ram_addr = AW'(CRC_ADDR); ram_data = crc; end
            default:     ;
        endcase
    end
endmodule

// V26 raw RGB565 160x120 JTAG diagnostic, derived from the adapter above.
module frame_snap_rgb #(
    parameter int    N_RESULTS  = 8,
    parameter string PROBE_NAME = "CCTL"
) (
    input  logic                    pclk,
    input  logic                    reset,         // synchronous to pclk, active high
    input  logic                    frame_start,   // a pulse between frames, before the first pixel
    input  logic                    px_valid,
    input  logic [15:0]             rgb,
    input  logic [8:0]              x,             // 0..319
    input  logic [7:0]              y,             // 0..239
    input  logic [32*N_RESULTS-1:0] results,       // word 0 in the top bits
    input  logic                    trigger,       // rising edge asks for a snapshot (asynchronous)
    output logic                    busy,
    output logic                    ready
);
    localparam int MODE      = 1;                  // reported to the PC through the probes
    localparam int W         = 160;
    localparam int H         = 120;
    localparam int FORMAT    = 1;
    localparam int ROW_WORDS = W;
    localparam int PIX0      = 7 + 2 * N_RESULTS;
    localparam int CRC_ADDR  = PIX0 + ROW_WORDS * H;
    localparam int DEPTH     = CRC_ADDR + 1;
    localparam int AW        = $clog2(DEPTH);
    localparam logic [16*7-1:0] HEADER = {16'h4752, 16'h4142, 16'd1, 16'(W), 16'(H), 16'(FORMAT), 16'(N_RESULTS)};

    function automatic logic [15:0] crc16_ccitt(input logic [15:0] c, input logic [7:0] b);
        logic [15:0] r;
        r = c ^ {b, 8'h00};
        for (int k = 0; k < 8; k++) r = r[15] ? ({r[14:0], 1'b0} ^ 16'h1021) : {r[14:0], 1'b0};
        return r;
    endfunction

    logic          ram_we;
    logic [AW-1:0] ram_addr;
    logic [15:0]   ram_data, ram_q;
    snapshot_ram #(.WIDTH(16), .DEPTH(DEPTH), .AW(AW), .HINT("ENABLE_RUNTIME_MOD=YES,INSTANCE_NAME=CRGB")) ram_u (
        .clk(pclk), .we(ram_we), .addr(ram_addr), .data(ram_data), .q(ram_q));

    logic [15:0] count = '0;
    logic        pc_req, pc_ack = 1'b0;
    snapshot_probes #(.ID(PROBE_NAME), .SW(1), .PW(21)) probes_u (
        .clk(pclk), .probe({count, pc_ack, busy, ready, 2'(MODE)}), .source(pc_req));

    logic [2:0] key_s = 3'b000;
    always_ff @(posedge pclk) key_s <= {key_s[1:0], trigger};
    wire key_edge = key_s[1] & ~key_s[2];

    // Every valid QVGA pixel is kept (adapted: the original keeps even raw pixels).
    logic       kept;
    logic [8:0] u;
    logic [7:0] v;
    
    always_comb begin
        u    = x >> 1;
        v    = y >> 1;
        kept = px_valid && !x[0] && !y[0] && (int'(u) < W) && (int'(v) < H);
    end

    enum logic [2:0] {S_IDLE, S_ARMED, S_CAPTURE, S_RESULTS, S_HEAD, S_CRC, S_CRC_WRITE} state = S_IDLE;
    logic [AW-1:0]           i = '0;
    logic                    folding = 1'b0;
    logic [15:0]             crc = 16'hFFFF;
    logic [32*N_RESULTS-1:0] results_q = '0;
    logic [16*PIX0-1:0]      head;
    assign head = {HEADER, results_q};
    logic                    ready_q = 1'b0;

    always_ff @(posedge pclk) begin
        if (reset) begin
            state <= S_IDLE;
            ready_q <= 1'b0;
            pc_ack <= pc_req;
        end else begin
            case (state)
                S_IDLE:      if (key_edge || pc_req != pc_ack) begin
                                 pc_ack <= pc_req;
                                 ready_q <= 1'b0;
                                 state  <= S_ARMED;
                             end
                S_ARMED:     if (frame_start) state <= S_CAPTURE;
                S_CAPTURE:   begin
                                 
                                 if (frame_start) state <= S_RESULTS;
                             end
                S_RESULTS:   if (px_valid) begin
                                 results_q <= results;
                                 i <= '0;
                                 state <= S_HEAD;
                             end
                S_HEAD:      if (i == AW'(PIX0 - 1)) begin i <= '0; folding <= 1'b0; crc <= 16'hFFFF; state <= S_CRC; end
                             else i <= i + 1'b1;
                S_CRC:       begin
                                 if (folding) crc <= crc16_ccitt(crc16_ccitt(crc, ram_q[15:8]), ram_q[7:0]);
                                 if (i == AW'(CRC_ADDR)) state <= S_CRC_WRITE;
                                 else begin i <= i + 1'b1; folding <= 1'b1; end
                             end
                S_CRC_WRITE: begin ready_q <= 1'b1; count <= count + 1'b1; state <= S_IDLE; end
                default:     state <= S_IDLE;
            endcase
        end
    end
    assign busy  = (state != S_IDLE);
    assign ready = ready_q;

    always_comb begin
        ram_we   = 1'b0;
        ram_addr = '0;
        ram_data = rgb;
        case (state)
            S_CAPTURE:   begin
                             ram_we   = kept;
                             ram_addr = AW'(PIX0 + int'(v) * ROW_WORDS + int'(u));
                             ram_data = rgb;
                         end
            S_HEAD:      begin ram_we = 1'b1; ram_addr = i; ram_data = head[16 * (PIX0 - 1 - int'(i)) +: 16]; end
            S_CRC:       ram_addr = i;
            S_CRC_WRITE: begin ram_we = 1'b1; ram_addr = AW'(CRC_ADDR); ram_data = crc; end
            default:     ;
        endcase
    end
endmodule
