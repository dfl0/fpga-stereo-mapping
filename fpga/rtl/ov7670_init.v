`timescale 1ns/1ps

/*
NOTES:
- This modules job is to just initialize the camera
- Starts automatically on RST release
- Interface
    - "done" indicates that startup has finished
- Output format: QQVGA (160x120) YUV422, byte order U0 Y0 V0 Y1 (UYVY, the default TSLB)
- Only the minimal registers are written (see REGISTER TABLE); add more groups later if the
  image needs it (window, AGC/AEC limits, color matrix, Linux driver "magic" values)
- Sequence: 2 ms powerup wait -> COM7 soft reset -> 10 ms wait -> write register table -> DONE
- TEST_PATTERN = 1 turns on the 8-bar color pattern (last table entry) for debugging
*/

module ov7670_init #(
    parameter integer SCCB_FREQ = 200_000,
    parameter integer TEST_PATTERN = 0
)(
    input wire clk,
    input wire rst,

    // sccb protocol interface
    output wire sio_c,
    inout wire sio_d,

    // module interface
    output wire done
);
    // HOOKUP SCCB WRITER
    reg [7:0] reg_addr, write_data;
    reg writer_valid;
    wire writer_ready;
    sccb_writer #(
        .CLK_FREQ(SCCB_FREQ)
    ) writer (
        .clk(clk),
        .rst(rst),
        .sio_c(sio_c),
        .sio_d(sio_d),
        .reg_addr(reg_addr),
        .write_data(write_data),
        .valid(writer_valid),
        .ready(writer_ready)
    );

    // REGISTER TABLE {addr, data}
    // cycle through the different configuration registers needed
    localparam integer NUM_REGS = 6;
    reg [15:0] rom_entry;
    reg [7:0] rom_idx;
    always @(*) begin
        case (rom_idx)
            8'd0: rom_entry = 16'h0C04; // COM3   enable downsample/crop/window
            8'd1: rom_entry = 16'h3E1A; // COM14  manual scaling, PCLK /4
            8'd2: rom_entry = 16'h7222; // SCALING_DCWCTR  downsample /4 horizontal and vertical
            8'd3: rom_entry = 16'h73F2; // SCALING_PCLK_DIV /4 (must match COM14)
            8'd4: rom_entry = 16'hA202; // SCALING_PCLK_DELAY
            // set color bars if TEST_PATTERN = 1
            8'd5: rom_entry = TEST_PATTERN ? 16'h71B5 : 16'h7135;
            default: rom_entry = 16'hFFFF;
        endcase
    end

    // STATE MACHINE
    localparam [2:0]    RESET_CAM = 3'd0,
                        RESET_CAM_WAIT = 3'd1,
                        WAIT_10_MS = 3'd2,
                        WRITE_REG = 3'd3,
                        WRITE_REG_WAIT = 3'd4,
                        DONE = 3'd5,
                        POWERUP_WAIT = 3'd6;
    reg [2:0] current_state;
    assign done = current_state == DONE; // done output tied reaching done state

    // 10 millis timer vars
    localparam integer CYCLES_10_MILLIS = 1_000_000; // basys 3 cycle count for 10 millis
    localparam integer CYCLES_POWERUP = 200_000; // 2 ms for XCLK to run before first SCCB access (datasheet wants ~1 ms)
    reg [$clog2(CYCLES_10_MILLIS)-1:0] timer_ctr;

    always @(posedge clk) begin
        if (rst) begin
            current_state <= POWERUP_WAIT;
            timer_ctr <= 0;
            writer_valid <= 0;
            rom_idx <= 0;
        end else begin
            case (current_state)
                POWERUP_WAIT: begin
                    if (timer_ctr == CYCLES_POWERUP-1) begin
                        current_state <= RESET_CAM;
                    end else begin
                        timer_ctr <= timer_ctr + 1;
                    end
                end
                RESET_CAM: begin
                    if (writer_ready) begin
                        reg_addr <= 8'h12;
                        write_data <= 8'h80; // COM7 soft reset, all registers back to default
                        writer_valid <= 1;
                        current_state <= RESET_CAM_WAIT;
                    end
                end
                RESET_CAM_WAIT: begin
                    writer_valid <= 0;
                    // writer_ready is still high on the first cycle after valid, so also require valid to have dropped
                    if (writer_ready && !writer_valid) begin
                        timer_ctr <= 0;
                        current_state <= WAIT_10_MS;
                    end
                end
                WAIT_10_MS: begin
                    if (timer_ctr == CYCLES_10_MILLIS-1) begin
                        rom_idx <= 0;
                        current_state <= WRITE_REG;
                    end else begin
                        timer_ctr <= timer_ctr + 1;
                    end
                end
                WRITE_REG: begin
                    if (rom_idx == NUM_REGS) begin
                        current_state <= DONE;
                    end else if (writer_ready) begin
                        reg_addr <= rom_entry[15:8];
                        write_data <= rom_entry[7:0];
                        writer_valid <= 1;
                        current_state <= WRITE_REG_WAIT;
                    end
                end
                WRITE_REG_WAIT: begin
                    writer_valid <= 0;
                    if (writer_ready && !writer_valid) begin
                        rom_idx <= rom_idx + 1;
                        current_state <= WRITE_REG;
                    end
                end
                DONE: begin
                end
                default: begin
                    current_state <= POWERUP_WAIT;
                end
            endcase
        end
    end
endmodule
