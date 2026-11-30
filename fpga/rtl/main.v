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
    // CONSTANTS
    // Clock Speeds
    localparam integer XCLK_FREQ = 25_000_000;
    localparam integer BAUD_RATE = 12_000_000;
    // Camera
    localparam integer WIDTH = 160; // QQVGA
    localparam integer HEIGHT = 120;
    // Y-ONLY: 1 byte (Y) per pixel, see camera_reader
    localparam integer FRAME_BYTES = WIDTH * HEIGHT;
    localparam integer ADDR_W = $clog2(FRAME_BYTES);
    localparam integer ROW_W = $clog2(HEIGHT);
    localparam TEST_PATTERN = 0;

    // TIME (microseconds since reset, used for all timestamps)
    reg [6:0] us_div;
    reg [63:0] time_us;
    always @(posedge clk) begin
        if (rst) begin
            us_div <= 0;
            time_us <= 0;
        end else if (us_div == 99) begin
            us_div <= 0;
            time_us <= time_us + 1'b1;
        end else begin
            us_div <= us_div + 1'b1;
        end
    end

    // CAMERA 1 HOOKUP
    wire [ADDR_W-1:0] cam_raddr; // shared by both cameras, driven by the uart controller
    wire cam1_frame_avail;
    wire [63:0] cam1_frame_ts;
    wire [7:0] cam1_rdata;
    reg cam1_release;
    camera_reader #(
        .XCLK_FREQ(XCLK_FREQ),
        .TEST_PATTERN(TEST_PATTERN),
        .WIDTH(WIDTH),
        .HEIGHT(HEIGHT)
    ) camera1 (
        .clk(clk),
        .rst(rst),
        .time_us(time_us),
        .sio_c(c1_sio_c),
        .sio_d(c1_sio_d),
        .xclk(c1_xclk),
        .pclk(c1_pclk),
        .href(c1_href),
        .vsync(c1_vsync),
        .d(c1_d),
        .frame_avail(cam1_frame_avail),
        .frame_ts(cam1_frame_ts),
        .raddr(cam_raddr),
        .rdata(cam1_rdata),
        .release_frame(cam1_release)
    );

    // CAMERA 2 HOOKUP
    wire cam2_frame_avail;
    wire [63:0] cam2_frame_ts;
    wire [7:0] cam2_rdata;
    reg cam2_release;
    camera_reader #(
        .XCLK_FREQ(XCLK_FREQ),
        .TEST_PATTERN(TEST_PATTERN),
        .WIDTH(WIDTH),
        .HEIGHT(HEIGHT)
    ) camera2 (
        .clk(clk),
        .rst(rst),
        .time_us(time_us),
        .sio_c(c2_sio_c),
        .sio_d(c2_sio_d),
        .xclk(c2_xclk),
        .pclk(c2_pclk),
        .href(c2_href),
        .vsync(c2_vsync),
        .d(c2_d),
        .frame_avail(cam2_frame_avail),
        .frame_ts(cam2_frame_ts),
        .raddr(cam_raddr),
        .rdata(cam2_rdata),
        .release_frame(cam2_release)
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
    localparam [1:0] CMD_IMU  = 2'd0,
                     CMD_CAM1 = 2'd1,
                     CMD_CAM2 = 2'd2;
    reg uart_start;
    reg [1:0] uart_cmd;
    wire uart_ready;
    reg [63:0] imu_ts;
    reg [95:0] imu_data;
    reg [ROW_W-1:0] cam1_row, cam2_row;
    uart_controller #(
        .BAUD_RATE(BAUD_RATE),
        .WIDTH(WIDTH),
        .HEIGHT(HEIGHT)
    ) uart (
        .clk(clk),
        .rst(rst),
        .tx(tx),
        .start(uart_start),
        .cmd(uart_cmd),
        .ready(uart_ready),
        .imu_ts(imu_ts),
        .imu_data(imu_data),
        .raddr(cam_raddr),
        .cam1_ts(cam1_frame_ts),
        .cam1_row(cam1_row),
        .cam1_rdata(cam1_rdata),
        .cam2_ts(cam2_frame_ts),
        .cam2_row(cam2_row),
        .cam2_rdata(cam2_rdata)
    );

    // SCHEDULER
    // picks the next packet every time the uart controller is ready:
    //   1. IMU reading waiting -> send it (IMU always first)
    //   2. otherwise send the next row of a camera with a frame, alternating cam1/cam2
    // after a camera's last row has been sent, its frame is released so the next one can swap in
    reg imu_pending;
    reg cam1_done, cam2_done; // last row sent, waiting for the packet to finish before release
    reg last_cam_was_cam1;    // for alternating between cameras

    // a camera can send if it has a frame that isn't finished or being released
    wire cam1_can_send = cam1_frame_avail && !cam1_done && !cam1_release;
    wire cam2_can_send = cam2_frame_avail && !cam2_done && !cam2_release;

    // DECISION (what to start this clk)
    always @(*) begin
        uart_start = 0;
        uart_cmd = CMD_IMU;
        if (uart_ready) begin
            if (imu_pending) begin
                uart_start = 1;
                uart_cmd = CMD_IMU;
            end else if (cam1_can_send && (!cam2_can_send || !last_cam_was_cam1)) begin
                uart_start = 1;
                uart_cmd = CMD_CAM1;
            end else if (cam2_can_send) begin
                uart_start = 1;
                uart_cmd = CMD_CAM2;
            end
        end
    end

    // BOOKKEEPING (pending flags, row counters, frame release)
    always @(posedge clk) begin
        if (rst) begin
            imu_pending <= 0;
            imu_ts <= 0;
            imu_data <= 0;
            cam1_row <= 0;
            cam2_row <= 0;
            cam1_done <= 0;
            cam2_done <= 0;
            cam1_release <= 0;
            cam2_release <= 0;
            last_cam_was_cam1 <= 0;
        end else begin
            cam1_release <= 0;
            cam2_release <= 0;

            // packet started: update whatever it was sent for
            if (uart_start) begin
                case (uart_cmd)
                    CMD_IMU: begin
                        imu_pending <= 0;
                    end
                    CMD_CAM1: begin
                        last_cam_was_cam1 <= 1;
                        if (cam1_row == HEIGHT - 1)
                            cam1_done <= 1;
                        else
                            cam1_row <= cam1_row + 1;
                    end
                    CMD_CAM2: begin
                        last_cam_was_cam1 <= 0;
                        if (cam2_row == HEIGHT - 1)
                            cam2_done <= 1;
                        else
                            cam2_row <= cam2_row + 1;
                    end
                endcase
            end

            // last row fully sent (uart ready again): release the frame, start over at row 0
            if (uart_ready && cam1_done) begin
                cam1_release <= 1;
                cam1_done <= 0;
                cam1_row <= 0;
            end
            if (uart_ready && cam2_done) begin
                cam2_release <= 1;
                cam2_done <= 0;
                cam2_row <= 0;
            end

            // new IMU reading (after the clear above, so a reading on the start clk isn't lost)
            if (imu_done) begin
                imu_ts <= time_us;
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
    reg dbg_frame_seen;   // camera1 has handed over its first full frame
    reg dbg_frame_toggle; // flips every time camera1 hands over a frame
    reg dbg_avail_prev;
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
            dbg_frame_seen <= 0;
            dbg_frame_toggle <= 0;
            dbg_avail_prev <= 0;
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
            dbg_avail_prev <= cam1_frame_avail;
            if (cam1_frame_avail) dbg_frame_seen <= 1;
            if (cam1_frame_avail && !dbg_avail_prev) dbg_frame_toggle <= ~dbg_frame_toggle;
        end
    end
    assign dbg_led = {dbg_frame_toggle, dbg_frame_seen, dbg_vsync_seen, dbg_href_seen, dbg_pclk_seen};

endmodule
