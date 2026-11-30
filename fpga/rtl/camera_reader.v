`timescale 1ns/1ps

/*
NOTES:
- One camera: ov7670_controller + 2 frame buffers in block RAM (double buffering)
    - the write port and read port run independently on different farmes
- Each frame buffer holds one complete frame, every byte (UYVY, 2 bytes per pixel)
    - FRAME_BYTES = 160*120*2 = 38,400 bytes per frame buffer, ~10 BRAM36 each
- Reader interface
    - when frame_avail goes high that means you can start reading
        - frame_ts is its timestamp
    - input raddr which is the current read idx, the max val is WIDTH*HEIGH*2-1
    - send a pulse to release_frame once the last byte is read
        - you start reading again when frame_avail goes up
*/

module camera_reader #(
    parameter integer XCLK_FREQ = 25_000_000,
    parameter integer SCCB_FREQ = 200_000,
    parameter integer TEST_PATTERN = 0, // set 1 for color bar
    parameter integer WIDTH = 160,
    parameter integer HEIGHT = 120,
    parameter integer FRAME_BYTES = WIDTH * HEIGHT * 2, // NOTE: 2 bytes per pixel
    parameter integer COL_W = $clog2(WIDTH*2),
    parameter integer ROW_W = $clog2(HEIGHT),
    parameter integer ADDR_W = $clog2(FRAME_BYTES)
)(
    input wire clk,
    input wire rst,
    input wire [63:0] time_us,

    // ov7670 pins
    output wire sio_c,
    inout wire sio_d,
    output wire xclk,
    input wire pclk,
    input wire href,
    input wire vsync,
    input wire [7:0] d,

    // camera reader interface
    output reg frame_avail,
    output reg [63:0] frame_ts, // time_us at the first byte of the frame
    input wire [ADDR_W-1:0] raddr,
    output reg [7:0] rdata,
    input wire release_frame
);
    // CAMERA
    wire init_done;
    wire frame_ready;
    wire pixel_valid;
    wire [7:0] pixel_byte;
    wire [COL_W-1:0] pixel_col;
    wire [ROW_W-1:0] pixel_row;
    ov7670_controller #(
        .XCLK_FREQ(XCLK_FREQ),
        .SCCB_FREQ(SCCB_FREQ),
        .TEST_PATTERN(TEST_PATTERN),
        .WIDTH(WIDTH),
        .HEIGHT(HEIGHT),
        .COL_CTR_W(COL_W),
        .ROW_CTR_W(ROW_W)
    ) camera (
        .clk(clk),
        .rst(rst),
        .sio_c(sio_c),
        .sio_d(sio_d),
        .xclk(xclk),
        .pclk(pclk),
        .href(href),
        .vsync(vsync),
        .d(d),
        .frame_ready(frame_ready),
        .pixel_valid(pixel_valid),
        .pixel_byte(pixel_byte),
        .pixel_col(pixel_col),
        .pixel_row(pixel_row)
    );

    // MEMORY: 2 complete frames
    // the camera writes one frame buffer while the reader reads the other
    (* ram_style = "block" *) reg [7:0] frame0 [0:FRAME_BYTES-1];
    (* ram_style = "block" *) reg [7:0] frame1 [0:FRAME_BYTES-1];
    reg frame_idx;

    // WRITE PORT (camera side, runs every clk)
    wire [ADDR_W-1:0] waddr = pixel_row * (WIDTH*2) + pixel_col; // byte index in the frame
    always @(posedge clk) begin
        if (pixel_valid) begin
            case (frame_idx)
                1'b0: frame0[waddr] <= pixel_byte;
                1'b1: frame1[waddr] <= pixel_byte;
            endcase
        end
    end

    // READ PORT (reader side, runs every clk, 1 clk latency)
    reg [7:0] rdata0, rdata1;
    always @(posedge clk) begin
        rdata0 <= frame0[raddr];
        rdata1 <= frame1[raddr];
    end
    // select the read port port corresponding to current frame block
    always @(*) begin
        case (frame_idx)
            1'b0: rdata = rdata1;
            1'b1: rdata = rdata0;
        endcase
    end

    // FRAME SWAP LOGIC
    // at every frame end: if the reader is free, hand it the finished frame (swap),
    reg [63:0] next_frame_ts;  // timestamp of the frame being written
    wire reader_free = !frame_avail || release_frame;
    always @(posedge clk) begin
        if (rst) begin
            frame_idx <= 0;
            frame_avail <= 0;
            frame_ts <= 0;
            next_frame_ts <= 0;
        end else begin
            if (pixel_valid && pixel_row == 0 && pixel_col == 0)
                next_frame_ts <= time_us;
            if (release_frame)
                frame_avail <= 0;
            if (frame_ready && reader_free) begin
                frame_idx <= !frame_idx; // swap
                frame_avail <= 1;
                frame_ts <= next_frame_ts;
            end
        end
    end
endmodule
