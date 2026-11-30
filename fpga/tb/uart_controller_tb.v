`timescale 1ns/1ps

// Sends packets through uart_controller and decodes the tx line byte by byte.
// Checks:
// - IMU packet: all 25 bytes match, data is latched on start, ready drops during the packet
// - CAM packets: header + 160 row bytes (Y-ONLY) read from a fake frame buffer with 1 clk read latency
module uart_controller_tb;
    localparam integer BAUD_RATE = 12_000_000;
    localparam integer BAUD_FREQ = 100_000_000 / BAUD_RATE; // clks per bit
    localparam integer WIDTH = 160;
    localparam integer HEIGHT = 120;
    localparam integer ROW_BYTES = WIDTH;            // Y-ONLY
    localparam integer FRAME_BYTES = WIDTH * HEIGHT; // Y-ONLY
    localparam integer ADDR_W = $clog2(FRAME_BYTES);

    reg clk = 0;
    reg rst = 1;
    always #5 clk = ~clk;

    reg start = 0;
    reg [1:0] cmd = 0;
    reg [$clog2(HEIGHT)-1:0] cam1_row = 0;
    reg [$clog2(HEIGHT)-1:0] cam2_row = 0;
    reg [63:0] imu_ts = 0;
    reg [95:0] imu_data = 0;
    reg [63:0] cam1_ts = 0;
    reg [63:0] cam2_ts = 0;
    wire [ADDR_W-1:0] raddr;
    wire tx, ready;

    // FAKE FRAME BUFFERS (same 1 clk read latency as camera_reader)
    // cam1 byte at address a = a[7:0], cam2 byte = a[7:0] ^ 8'hFF
    reg [7:0] cam1_rdata, cam2_rdata;
    always @(posedge clk) begin
        cam1_rdata <= raddr[7:0];
        cam2_rdata <= raddr[7:0] ^ 8'hFF;
    end

    uart_controller #(.BAUD_RATE(BAUD_RATE), .WIDTH(WIDTH), .HEIGHT(HEIGHT)) dut (
        .clk(clk), .rst(rst), .tx(tx),
        .start(start), .cmd(cmd), .ready(ready),
        .imu_ts(imu_ts), .imu_data(imu_data),
        .raddr(raddr),
        .cam1_ts(cam1_ts), .cam1_row(cam1_row), .cam1_rdata(cam1_rdata),
        .cam2_ts(cam2_ts), .cam2_row(cam2_row), .cam2_rdata(cam2_rdata)
    );

    // UART DECODER: returns the next byte on the tx line
    task read_byte(output [7:0] b);
        integer i;
        begin
            @(negedge tx);
            repeat (BAUD_FREQ/2) @(posedge clk); // middle of start bit
            for (i = 0; i < 8; i = i + 1) begin
                repeat (BAUD_FREQ) @(posedge clk);
                b[i] = tx;
            end
            repeat (BAUD_FREQ) @(posedge clk); // stop bit
        end
    endtask

    // pulse start with the given command
    task send(input [1:0] c);
        begin
            @(posedge clk);
            cmd <= c;
            start <= 1;
            @(posedge clk);
            start <= 0;
        end
    endtask

    integer errors = 0;
    task check(input integer k, input [7:0] got, input [7:0] want);
        begin
            if (got !== want) begin
                if (errors < 10) $display("  FAIL: byte %0d got %h want %h", k, got, want);
                errors = errors + 1;
            end
        end
    endtask

    // expected IMU packet
    localparam [63:0] TS = 64'h0011223344556677;
    localparam [95:0] IMU = 96'h8899AABBCCDDEEFF01020304;
    localparam integer IMU_N = 25;
    wire [IMU_N*8-1:0] imu_expected = {32'hA55AC33C, 8'h01, TS, IMU};

    // read a camera packet and check it against the fake frame buffer
    task check_cam(input [7:0] type_byte, input [63:0] ts, input [6:0] row, input [7:0] flip);
        integer k;
        reg [7:0] b;
        reg [103:0] header; // magic(4) type(1) ts(8)
        integer addr;
        begin
            header = {32'hA55AC33C, type_byte, ts};
            for (k = 0; k < 13; k = k + 1) begin
                read_byte(b);
                check(k, b, header[8*(12-k) +: 8]);
            end
            read_byte(b);
            check(13, b, {1'b0, row});
            for (k = 0; k < ROW_BYTES; k = k + 1) begin
                read_byte(b);
                addr = row * ROW_BYTES + k;
                check(14 + k, b, addr[7:0] ^ flip);
            end
        end
    endtask

    integer k;
    reg [7:0] b;
    initial begin
        $dumpfile("sim/uart_controller.vcd");
        $dumpvars(0, uart_controller_tb);
        repeat (4) @(posedge clk);
        rst <= 0;
        repeat (4) @(posedge clk);

        // IMU: start, then change the inputs right away (must not affect the packet)
        $display("-- IMU packet");
        imu_ts <= TS;
        imu_data <= IMU;
        send(2'd0);
        imu_ts <= 64'hDEADDEADDEADDEAD;
        imu_data <= 96'hDEAD;
        @(posedge clk);
        if (ready !== 0) begin $display("  FAIL: ready still high after start"); errors = errors + 1; end
        for (k = 0; k < IMU_N; k = k + 1) begin
            read_byte(b);
            check(k, b, imu_expected[8*(IMU_N-1-k) +: 8]);
        end
        wait (ready);

        // CAM1 row 5
        $display("-- CAM1 row 5");
        cam1_ts <= 64'h1111111111111111;
        cam1_row <= 5;
        cam2_row <= 77; // must not be used for a cam1 packet
        send(2'd1);
        check_cam(8'h02, 64'h1111111111111111, 7'd5, 8'h00);
        wait (ready);

        // CAM2 last row (119)
        $display("-- CAM2 row 119");
        cam2_ts <= 64'h2222222222222222;
        cam2_row <= 119;
        send(2'd2);
        check_cam(8'h03, 64'h2222222222222222, 7'd119, 8'hFF);
        wait (ready);

        if (errors == 0) $display("ALL TESTS PASSED");
        else $display("%0d ERROR(S)", errors);
        $finish;
    end

    initial begin
        #5_000_000;
        $display("TIMEOUT");
        $finish;
    end
endmodule
