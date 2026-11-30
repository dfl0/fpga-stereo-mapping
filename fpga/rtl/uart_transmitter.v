`timescale 1ns/1ps

/*
NOTES
- Supports max 12Mbaud (limited by Basys3's onboard FTH2332 chip)
    - No check included, up to module user
    - BAUD_FREQ is rounded down, so 12Mbaud actually runs at 100M/8 = 12.5Mbaud
- User guide
    - Wait until ready is 1, then set start to 1 for one clk with data valid on that same clk
    - data is latched on that clk, so it can change right after
    - valid pulses for 1 clk when the byte (incl. stop bit) has been fully sent
- Hardcoded constants:
    - 8 bits of data
    - 10 bits transmitted per uart packet (start + 8 data + stop), each exactly 1 baud period
*/

module uart_transmitter #(
    parameter integer BAUD_RATE = 115_200
)(
    // hardware pins
    input wire clk,
    input wire rst,
    output reg tx,

    // logic pins
    output reg valid,
    output reg ready,
    input wire start,
    input wire [7:0] data
);
    // constants
    localparam READY    = 1'b0,
               TRANSMIT = 1'b1;
    localparam integer CLK_HZ = 100_000_000;
    localparam integer BAUD_FREQ = CLK_HZ / BAUD_RATE;

    // internal
    reg [$clog2(BAUD_FREQ):0] baud_counter;
    reg [3:0] bit_index; // bit currently on the tx line
    reg [9:0] uart_packet;
    reg current_state;

    // procedural
    always @(posedge clk) begin
        if (rst) begin
            ready <= 1;
            tx <= 1;
            valid <= 0;
            current_state <= READY;
        end else begin
            valid <= 0;
            case (current_state)
                READY: begin
                    // line idles high until a byte comes in
                    tx <= 1;
                    if (start) begin
                        // latch the byte and put the start bit on the line right away
                        uart_packet <= {1'b1, data, 1'b0}; // stop, data (LSB first), start
                        tx <= 0;
                        bit_index <= 0;
                        baud_counter <= 0;
                        ready <= 0;
                        current_state <= TRANSMIT;
                    end
                end
                TRANSMIT: begin
                    // hold each bit for one full BAUD_FREQ period
                    if (baud_counter == BAUD_FREQ - 1) begin
                        baud_counter <= 0;
                        if (bit_index == 9) begin
                            // stop bit has been held a full period, byte done
                            valid <= 1;
                            ready <= 1;
                            current_state <= READY;
                        end else begin
                            tx <= uart_packet[bit_index + 1];
                            bit_index <= bit_index + 1;
                        end
                    end else begin
                        baud_counter <= baud_counter + 1;
                    end
                end
            endcase
        end
    end

endmodule
