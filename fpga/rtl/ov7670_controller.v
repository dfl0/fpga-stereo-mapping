`timescale 1ns/1ps

/*
NOTES: 
- You have to manually change this module to match the video res you are using
- XCLK range for OV7670 is 10-48 Mhz
    - Higher FREQ is faster but harder for FPGA to keep track (since pclk is so fast)
    - 25 Mhz gives 30fps for VGA and QQVGA so thats a good target
- SCCB upper bound for freq is 400Khz
- Since the camera signals are different clock, we have to synchronize them
- Output is a raw byte stream + metadata (pixel_valid/pixel_byte/pixel_col/pixel_row)
    - pixel_col counts bytes in the line (2 per pixel), pixel_row counts lines
    - with the default UYVY order, odd pixel_col bytes are Y
*/

module ov7670_controller #(
    parameter integer XCLK_FREQ = 24_000_000,
    parameter integer SCCB_FREQ = 200_000,
    parameter integer TEST_PATTERN = 0, // set 1 for color bar
    parameter integer WIDTH = 160,
    parameter integer HEIGHT = 120,

    parameter integer COL_CTR_W = $clog2(WIDTH*2),
    parameter integer ROW_CTR_W = $clog2(HEIGHT)
)(
    input wire clk,
    input wire rst,

    // sccb protocol
    output wire sio_c,
    inout wire sio_d,

    // video peripherals
    output reg xclk, // ov7670 system clk input
    input wire pclk, // pixel clock
    input wire href, // horizontal timing
    input wire vsync, // vertical timing
    input wire [7:0] d,

    // module interface
    output reg frame_ready, // 1 clk pulse when a full frame has been streamed out

    // pixel byte stream
    output reg pixel_valid, // 1 clk pulse per received byte
    output reg [7:0] pixel_byte,
    output reg [COL_CTR_W-1:0] pixel_col, // byte index in the line
    output reg [ROW_CTR_W-1:0] pixel_row // line index in the frame
);

    // HOOKUP OV7670 INITIALIZER
    wire init_done;
    ov7670_init #(.SCCB_FREQ(SCCB_FREQ), .TEST_PATTERN(TEST_PATTERN)) init (
        .clk(clk),
        .rst(rst),
        .sio_c(sio_c),
        .sio_d(sio_d),
        .done(init_done)
    );

    // XCLK
    localparam integer XCLK_HP_CYCLES = 100_000_000 / XCLK_FREQ / 2;
    localparam integer XCLK_DIV_WIDTH = $clog2(XCLK_HP_CYCLES);
    reg [XCLK_DIV_WIDTH:0] xclk_div_ctr;
    always @(posedge clk) begin
        if (rst) begin
            xclk <= 0;
            xclk_div_ctr <= 0;
        end else begin
            if (xclk_div_ctr == XCLK_HP_CYCLES-1) begin
                xclk <= !xclk;
                xclk_div_ctr <= 0;
            end else begin
                xclk_div_ctr <= xclk_div_ctr + 1;
            end
        end
    end

    // SYNCHRONIZATION + EVENTS
    // clk edge after PCLK rose, inside the camera's data-valid window.
    (* ASYNC_REG = "TRUE" *) reg [1:0] pclk_s, href_s, vsync_s;
    (* ASYNC_REG = "TRUE" *) reg [7:0] d_s0, d_s1;
    reg pclk_prev, href_prev, vsync_prev;
    wire pclk_rise = pclk_s[1] && !pclk_prev;
    wire href_sample = href_s[1];
    wire vsync_sample = vsync_s[1];
    wire [7:0] d_sample = d_s1;
    always @(posedge clk) begin
        if (rst) begin
            pclk_s     <= 2'b0;
            href_s     <= 2'b0;
            vsync_s    <= 2'b0;
            d_s0       <= 8'b0;
            d_s1       <= 8'b0;
            pclk_prev  <= 1'b0;
            href_prev  <= 1'b0;
            vsync_prev <= 1'b0;
        end else begin
            pclk_s <= {pclk_s[0], pclk};
            href_s <= {href_s[0], href};
            vsync_s <= {vsync_s[0], vsync};
            d_s0 <= d;
            d_s1 <= d_s0;
            pclk_prev <= pclk_s[1];
            if (pclk_rise) begin
                href_prev <= href_sample;
                vsync_prev <= vsync_sample;
            end
        end
    end
    wire byte_valid = pclk_rise &&  href_sample;
    wire href_fall  = pclk_rise && !href_sample && href_prev;
    wire vsync_rise = pclk_rise && vsync_sample && !vsync_prev;

    // VIDEO CAPTURE LOGIC
    localparam STARTUP  = 1'b0,
               CAPTURE  = 1'b1;
    reg current_state;
    reg [COL_CTR_W-1:0] cur_col;
    reg [ROW_CTR_W-1:0] cur_row;
    always @(posedge clk) begin
        if (rst) begin
            current_state <= STARTUP;
            frame_ready <= 0;
            pixel_valid <= 0;
            cur_row <= 0;
            cur_col <= 0;
        end else begin
            frame_ready <= 0;
            pixel_valid <= 0;
            case (current_state)
                STARTUP: begin
                    if (init_done && vsync_rise) begin
                        current_state <= CAPTURE;
                        cur_row <= 0;
                        cur_col <= 0;
                    end
                end
                CAPTURE: begin
                    // one frame fully processed
                    if (vsync_rise) begin
                        frame_ready <= 1;
                        cur_row <= 0;
                        cur_col <= 0;
                    end
                    // if we received a new byte for current row
                    if (byte_valid) begin
                        pixel_valid <= 1;
                        pixel_byte <= d_sample;
                        pixel_col <= cur_col;
                        pixel_row <= cur_row;
                        cur_col <= cur_col + 1;
                    end
                    // done reading current row
                    if (href_fall) begin
                        cur_row <= cur_row + 1;
                        cur_col <= 0;
                    end
                end
                // NOTE: this wont actually rerun startup sequence, that only happens on reset
                default: begin
                    current_state <= STARTUP;
                end
            endcase
        end
    end
endmodule
