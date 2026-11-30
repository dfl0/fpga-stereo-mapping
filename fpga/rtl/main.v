`timescale 1ns/1ps

module main (
    input wire clk,

    // debug
    input wire rst, // V17
    output wire init_error, // E19
    output wire [4:0] dbg_led, // LD0, LD2, LD3, LD4, LD5 (see DEBUG section)

    // uart
    output wire tx,

    // icm20948
    output wire cs_n,  // JA4 -> CS
    output wire sck,   // JB1 -> SCL
    output wire mosi,  // JB7 -> SDA
    input wire miso,   // JA10 -> SDO

    // camera1 (JB + JC)
    output wire c1_sio_c,
    inout wire c1_sio_d,
    output wire c1_xclk,
    input wire c1_pclk,
    input wire c1_href,
    input wire c1_vsync,
    input wire [7:0] c1_d,

    // camera2 (JA + JXADC)
    output wire c2_sio_c,
    inout wire c2_sio_d,
    output wire c2_xclk,
    input wire c2_pclk,
    input wire c2_href,
    input wire c2_vsync,
    input wire [7:0] c2_d
);
    // CAMERA 1 HOOKUP
    localparam integer CROP_W = 8;
    localparam integer CROP_H = 8;
    wire camera1_ready;
    wire camera1_init_done;
    wire [CROP_W*CROP_H*16-1:0] camera1_image;
    ov7670_controller #(
        .XCLK_FREQ(25_000_000),
        .WIDTH(160),
        .HEIGHT(120),
        .CROP_W(CROP_W),
        .CROP_H(CROP_H)
    ) camera1 (
        .clk(clk),
        .rst(rst),
        .sio_c(c1_sio_c),
        .sio_d(c1_sio_d),
        .xclk(c1_xclk),
        .pclk(c1_pclk),
        .href(c1_href),
        .vsync(c1_vsync),
        .d(c1_d),
        .init_done(camera1_init_done),
        .frame_ready(camera1_ready),
        .image(camera1_image)
    );

    // CAMERA 2 HOOKUP
    // NOTE: camera2 isn't in the uart packet yet, so synthesis will trim its capture logic
    wire camera2_ready;
    wire camera2_init_done;
    wire [CROP_W*CROP_H*16-1:0] camera2_image;
    ov7670_controller #(
        .XCLK_FREQ(25_000_000),
        .WIDTH(160),
        .HEIGHT(120),
        .CROP_W(CROP_W),
        .CROP_H(CROP_H)
    ) camera2 (
        .clk(clk),
        .rst(rst),
        .sio_c(c2_sio_c),
        .sio_d(c2_sio_d),
        .xclk(c2_xclk),
        .pclk(c2_pclk),
        .href(c2_href),
        .vsync(c2_vsync),
        .d(c2_d),
        .init_done(camera2_init_done),
        .frame_ready(camera2_ready),
        .image(camera2_image)
    );

    // IMU HOOKUP
    wire [15:0] accel_x,
                accel_y,
                accel_z,
                gyro_x,
                gyro_y,
                gyro_z;
    wire imu_done;
    icm20948_controller imu (
        .clk(clk),
        .rst(rst),
        .accel_x(accel_x),
        .accel_y(accel_y),
        .accel_z(accel_z),
        .gyro_x(gyro_x),
        .gyro_y(gyro_y),
        .gyro_z(gyro_z),
        .valid(imu_done),
        .init_error(init_error),
        .cs_n(cs_n),
        .sck(sck),
        .mosi(mosi),
        .miso(miso)
    );
    
    // UART HOOKUP
    localparam [15:0] MAGIC_HEADER = 16'hABCD;
    localparam integer IMAGE_BITS = CROP_W * CROP_H * 16;
    localparam integer FRAME_SIZE = 16 + 64 + 96 + IMAGE_BITS;
    reg [6:0] us_div;
    reg [63:0] time_us, imu_time_us;
    reg [95:0] imu_data;
    reg [IMAGE_BITS-1:0] latest_image;
    reg imu_pending;
    wire uart_ready;
    wire uart_start = imu_pending && uart_ready;
    uart_controller #(
        .BAUD_RATE(12_000_000),
        .FRAME_SIZE(FRAME_SIZE)
    ) uart(
        .clk(clk),
        .rst(rst),
        .tx(tx),
        .frame({MAGIC_HEADER, imu_time_us, imu_data, latest_image}),
        .start(uart_start),
        .ready(uart_ready)
    );

    // NOTE: this would be a good place to add scheduler
    always @(posedge clk) begin
        if (rst) begin
            us_div <= 0;
            time_us <= 0;
            imu_pending <= 0;
            latest_image <= 0;
        end else begin
            if (us_div == 99) begin
                us_div <= 0;
                time_us <= time_us + 1'b1;
            end else begin
                us_div <= us_div + 1'b1;
            end
            if (camera1_ready)
                latest_image <= camera1_image;
            if (uart_start)
                imu_pending <= 0;
            if (imu_done) begin
                imu_time_us <= time_us;
                imu_data <= {accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z};
                imu_pending <= 1;
            end
        end
    end

    // DEBUG
    // camera1 only
    // pclk/href/vsync are too fast to see on an LED, so each LED latches on once
    // a rising edge has been seen and stays on until rst
    (* ASYNC_REG = "TRUE" *) reg [1:0] dbg_pclk_s, dbg_href_s, dbg_vsync_s;
    reg dbg_pclk_prev, dbg_href_prev, dbg_vsync_prev;
    reg dbg_pclk_seen, dbg_href_seen, dbg_vsync_seen;
    reg dbg_frame_toggle; // flips on every completed camera frame (blinks while frames flow)
    always @(posedge clk) begin
        if (rst) begin
            dbg_pclk_s <= 0;
            dbg_href_s <= 0;
            dbg_vsync_s <= 0;
            dbg_pclk_prev <= 0;
            dbg_href_prev <= 0;
            dbg_vsync_prev <= 0;
            dbg_pclk_seen <= 0;
            dbg_href_seen <= 0;
            dbg_vsync_seen <= 0;
            dbg_frame_toggle <= 0;
        end else begin
            dbg_pclk_s <= {dbg_pclk_s[0], c1_pclk};
            dbg_href_s <= {dbg_href_s[0], c1_href};
            dbg_vsync_s <= {dbg_vsync_s[0], c1_vsync};
            dbg_pclk_prev <= dbg_pclk_s[1];
            dbg_href_prev <= dbg_href_s[1];
            dbg_vsync_prev <= dbg_vsync_s[1];
            if (dbg_pclk_s[1] && !dbg_pclk_prev) dbg_pclk_seen <= 1;
            if (dbg_href_s[1] && !dbg_href_prev) dbg_href_seen <= 1;
            if (dbg_vsync_s[1] && !dbg_vsync_prev) dbg_vsync_seen <= 1;
            if (camera1_ready) dbg_frame_toggle <= ~dbg_frame_toggle;
        end
    end
    assign dbg_led = {dbg_frame_toggle, camera1_init_done, dbg_vsync_seen, dbg_href_seen, dbg_pclk_seen};

endmodule
