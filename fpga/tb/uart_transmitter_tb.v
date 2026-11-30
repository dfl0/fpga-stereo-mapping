`timescale 1ns/1ps

// Sends bytes back to back (start as soon as ready) and decodes the tx line.
// Checks every byte decodes correctly and that a byte takes ~10 bit periods (not 11).
module uart_transmitter_tb;
    localparam integer BAUD_RATE = 12_000_000;
    localparam integer BAUD_FREQ = 100_000_000 / BAUD_RATE; // clks per bit
    localparam integer N = 6;

    reg clk = 0;
    reg rst = 1;
    always #5 clk = ~clk;

    reg start = 0;
    reg [7:0] data = 0;
    wire tx, valid, ready;

    uart_transmitter #(.BAUD_RATE(BAUD_RATE)) dut (
        .clk(clk), .rst(rst), .tx(tx),
        .valid(valid), .ready(ready), .start(start), .data(data)
    );

    reg [7:0] bytes [0:N-1];
    initial begin
        bytes[0] = 8'hA5; bytes[1] = 8'h5A; bytes[2] = 8'hC3;
        bytes[3] = 8'h3C; bytes[4] = 8'h00; bytes[5] = 8'hFF;
    end

    // FEEDER: start the next byte on the first clk ready is high, change data right after
    integer sent = 0;
    always @(posedge clk) begin
        start <= 0;
        if (!rst && ready && !start && sent < N) begin
            start <= 1;
            data <= bytes[sent];
            sent <= sent + 1;
        end else begin
            data <= 8'hEE; // garbage when not starting, must not be sent
        end
    end

    // DECODER: on each start bit, sample the middle of every bit
    integer errors = 0;
    integer received = 0;
    integer clk_count = 0;
    integer last_start = -1;
    always @(posedge clk) clk_count <= clk_count + 1;

    integer i;
    reg [7:0] rx;
    initial begin
        @(negedge rst);
        while (received < N) begin
            @(negedge tx);
            if (last_start >= 0)
                $display("byte %0d start bit %0d clks after the previous one (ideal %0d)",
                         received, clk_count - last_start, 10*BAUD_FREQ);
            if (last_start >= 0 && clk_count - last_start > 10*BAUD_FREQ + 2) begin
                $display("  FAIL: byte period too long");
                errors = errors + 1;
            end
            last_start = clk_count;
            repeat (BAUD_FREQ/2) @(posedge clk); // middle of start bit
            if (tx !== 0) begin $display("  FAIL: start bit not low"); errors = errors + 1; end
            for (i = 0; i < 8; i = i + 1) begin
                repeat (BAUD_FREQ) @(posedge clk);
                rx[i] = tx;
            end
            repeat (BAUD_FREQ) @(posedge clk); // middle of stop bit
            if (tx !== 1) begin $display("  FAIL: stop bit not high"); errors = errors + 1; end
            if (rx !== bytes[received]) begin
                $display("  FAIL: byte %0d got %h want %h", received, rx, bytes[received]);
                errors = errors + 1;
            end else
                $display("  byte %0d = %h ok", received, rx);
            received = received + 1;
        end
        repeat (4*BAUD_FREQ) @(posedge clk);
        if (errors == 0) $display("ALL TESTS PASSED");
        else $display("%0d ERROR(S)", errors);
        $finish;
    end

    initial begin
        $dumpfile("sim/uart_transmitter.vcd");
        $dumpvars(0, uart_transmitter_tb);
        repeat (4) @(posedge clk);
        rst <= 0;
        #1_000_000;
        $display("TIMEOUT");
        $finish;
    end
endmodule
