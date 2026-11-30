`timescale 1ns/1ps

/*
NOTES
- Builds packets from 3 input streams (imu, camera1/2) and sends them byte by byte through uart_transmitter
- Module interface
    - ready indicates wheter controller is ready to send next packet
    - cmd is the type of packet to send
    - start should be pulsed for 1 clk to start sending packet
        - packet data is all loaded/latched so wires can change outside
- Packet types (all multi-byte fields are MSB first)
    - every packet starts with MAGIC = A5 5A C3 3C, so the receiver can find packet starts
    - IMU: MAGIC(4) | 0x01 | imu_ts(8) | imu_data(12) = 25 bytes
    - CAM: MAGIC(4) | 0x02 (cam1) or 0x03 (cam2) | frame_ts(8) | row_idx(1) | row_data(WIDTH) = 174 bytes
        - Y-ONLY: row_data is the Y (brightness) byte of each pixel, see camera_reader
        - WIDTH will be 160 for QQVGA (our choice)
*/

module uart_controller #(
    parameter integer BAUD_RATE = 12_000_000,

    // ensure this matches camera reader module interface
    parameter integer WIDTH = 160,
    parameter integer HEIGHT = 120,
    // Y-ONLY: 1 byte per pixel, must match camera_reader
    parameter integer FRAME_BYTES = WIDTH * HEIGHT,
    parameter integer ADDR_W = $clog2(FRAME_BYTES),
    parameter integer ROW_W = $clog2(HEIGHT) // row is sent as 1 byte, so HEIGHT <= 256
)(
    // hardware pins
    input wire clk,
    input wire rst,
    output wire tx,

    // scheduler interface
    input wire start,
    input wire [1:0] cmd,
    output wire ready,

    // imu data
    input wire [63:0] imu_ts,
    input wire [95:0] imu_data,

    // camera readers
    output wire [ADDR_W-1:0] raddr, // shared by cam1 and cam2 (for simplicity)
    input wire [63:0] cam1_ts,
    input wire [ROW_W-1:0] cam1_row,
    input wire [7:0] cam1_rdata,
    input wire [63:0] cam2_ts,
    input wire [ROW_W-1:0] cam2_row,
    input wire [7:0] cam2_rdata
);
    // COMMANDS / PACKET FORMAT
    localparam [1:0] CMD_IMU  = 2'd0,
                     CMD_CAM1 = 2'd1,
                     CMD_CAM2 = 2'd2;
    localparam [31:0] MAGIC = 32'hA55AC33C;
    localparam [7:0] TYPE_IMU  = 8'h01,
                     TYPE_CAM1 = 8'h02,
                     TYPE_CAM2 = 8'h03;
    localparam integer IMU_PACKET_BYTES = 4 + 1 + 8 + 12; // magic | type | ts | imu
    // Y-ONLY: a row is WIDTH Y bytes
    localparam integer ROW_BYTES = WIDTH;
    localparam integer CAM_HEADER_BYTES = 4 + 1 + 8 + 1; // magic | type | ts | row
    localparam integer CAM_PACKET_BYTES = CAM_HEADER_BYTES + ROW_BYTES; // header | row pixels

    // TRANSMITTER
    reg [7:0] tx_data;
    reg tx_start;
    wire tx_valid;
    wire tx_ready;
    uart_transmitter #(
        .BAUD_RATE(BAUD_RATE)
    ) transmitter (
        .clk(clk),
        .rst(rst),
        .tx(tx),
        .start(tx_start),
        .valid(tx_valid),
        .ready(tx_ready),
        .data(tx_data)
    );

    // PACKET METADATA
    // copied on start, so the inputs can change while the packet is being sent
    reg [1:0] packet_cmd;
    reg [63:0] packet_ts;
    reg [95:0] packet_imu;
    // for camera packets
    reg [ROW_W-1:0] packet_row;
    wire [7:0] packet_row_byte = packet_row; // row padded to 1 byte (for transmission)

    // PACKET CONTENTS (all except camera raw row data)
    wire [IMU_PACKET_BYTES*8-1:0] imu_packet = {MAGIC, TYPE_IMU, packet_ts, packet_imu};
    wire [CAM_HEADER_BYTES*8-1:0] cam1_header = {MAGIC, TYPE_CAM1, packet_ts, packet_row_byte};
    wire [CAM_HEADER_BYTES*8-1:0] cam2_header = {MAGIC, TYPE_CAM2, packet_ts, packet_row_byte};

    // CALCULATE NEXT BYTE (MSB first)
    reg [8:0] byte_idx;
    reg [8:0] packet_len;
    reg [7:0] cur_byte;
    assign raddr = packet_row * ROW_BYTES + (byte_idx - CAM_HEADER_BYTES);
    always @(*) begin
        case (packet_cmd)
            CMD_CAM1: begin
                packet_len = CAM_PACKET_BYTES;
                if (byte_idx < CAM_HEADER_BYTES)
                    cur_byte = cam1_header[CAM_HEADER_BYTES*8-1 - 8*byte_idx -: 8];
                else
                    cur_byte = cam1_rdata;
            end
            CMD_CAM2: begin
                packet_len = CAM_PACKET_BYTES;
                if (byte_idx < CAM_HEADER_BYTES)
                    cur_byte = cam2_header[CAM_HEADER_BYTES*8-1 - 8*byte_idx -: 8];
                else
                    cur_byte = cam2_rdata;
            end
            default: begin // send IMU by default
                packet_len = IMU_PACKET_BYTES;
                cur_byte = imu_packet[IMU_PACKET_BYTES*8-1 - 8*byte_idx -: 8];
            end
        endcase
    end

    // STATE MACHINE
    localparam [1:0] IDLE      = 2'd0,
                     SEND_BYTE = 2'd1,
                     WAIT_BYTE = 2'd2;
    reg [1:0] current_state;
    assign ready = current_state == IDLE; // only ready in IDLE state

    always @(posedge clk) begin
        if (rst) begin
            tx_start <= 0;
            byte_idx <= 0;
            current_state <= IDLE;
        end else begin
            case (current_state)
                IDLE: begin
                    if (start) begin
                        // latch data 
                        packet_cmd <= cmd;
                        packet_imu <= imu_data;
                        case (cmd)
                            CMD_CAM1: begin
                                packet_ts <= cam1_ts;
                                packet_row <= cam1_row;
                            end
                            CMD_CAM2: begin
                                packet_ts <= cam2_ts;
                                packet_row <= cam2_row;
                            end
                            default: begin // CMD_IMU
                                packet_ts <= imu_ts;
                                packet_row <= 0;
                            end
                        endcase
                        // start sending
                        byte_idx <= 0;
                        current_state <= SEND_BYTE;
                    end
                end
                SEND_BYTE: begin
                    if (tx_ready) begin
                        tx_data <= cur_byte;
                        tx_start <= 1;
                        byte_idx <= byte_idx + 1;
                        current_state <= WAIT_BYTE;
                    end
                end
                WAIT_BYTE: begin
                    tx_start <= 0;
                    if (tx_valid) begin
                        if (byte_idx == packet_len)
                            current_state <= IDLE; // last byte sent
                        else
                            current_state <= SEND_BYTE;
                    end
                end
                default: begin
                    current_state <= IDLE;
                end
            endcase
        end
    end
endmodule
