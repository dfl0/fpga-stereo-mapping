"""
Raw packet dump for the FPGA UART stream.

Splits the byte stream at every MAGIC (A5 5A C3 3C) and prints each packet as hex,
16 bytes per line, with a blank line between packets. Doesn't assume packet lengths,
so it also shows garbage / partial packets as they really arrived.

Packets (see fpga/rtl/uart_controller.v, all multi-byte fields MSB first):
    IMU: MAGIC(4) | 0x01 | imu_ts(8) | imu_data(12)                      = 25 bytes
    CAM: MAGIC(4) | 0x02/0x03 | frame_ts(8) | row(1) | row pixels(160)   = 174 bytes
         (Y-ONLY: 1 brightness byte per pixel)

Requirements: pyserial
"""

import time

import serial

PORT = "COM7"
BAUD_RATE = 12_000_000
MAGIC = bytes([0xA5, 0x5A, 0xC3, 0x3C])
BYTES_PER_LINE = 16

TYPE_NAMES = {0x01: "IMU", 0x02: "CAM1", 0x03: "CAM2"}
EXPECTED_LEN = {0x01: 25, 0x02: 174, 0x03: 174}


def print_packet(n, packet: bytes):
    """Print one packet: a short label line, then hex lines, then a blank line."""
    if packet.startswith(MAGIC) and len(packet) > len(MAGIC):
        ptype = packet[len(MAGIC)]
        name = TYPE_NAMES.get(ptype, f"type 0x{ptype:02X}?")
        expected = EXPECTED_LEN.get(ptype)
        ok = "" if expected == len(packet) else f"  (expected {expected})"
        print(f"[{n}] {name}  {len(packet)} bytes{ok}")
    else:
        print(f"[{n}] no magic  {len(packet)} bytes")
    for i in range(0, len(packet), BYTES_PER_LINE):
        line = packet[i:i + BYTES_PER_LINE]
        print(f"  {i:04d}: " + " ".join(f"{b:02X}" for b in line))
    print()


def main():
    try:
        with serial.Serial(
            port=PORT,
            baudrate=BAUD_RATE,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.1,
        ) as ser:
            ser.reset_input_buffer()
            print(f"Listening on {PORT} at {BAUD_RATE} baud (8N1). Press Ctrl+C to stop.\n")
            buf = bytearray()
            n = 0
            total_bytes = 0
            last_status = time.perf_counter()
            while True:
                # status line every second, so "nothing printed" can be told apart
                # from "no bytes at all" and "bytes but no MAGIC found"
                now = time.perf_counter()
                if now - last_status >= 1.0:
                    print(f"-- {total_bytes:,} bytes received, {n} packets, "
                          f"{len(buf)} bytes waiting for the next MAGIC --")
                    if n == 0 and buf:
                        # no MAGIC found yet: show what is actually arriving
                        print("   first bytes: " + " ".join(f"{b:02X}" for b in buf[:32]))
                    last_status = now
                chunk = ser.read(ser.in_waiting or 1)
                if not chunk:
                    continue
                total_bytes += len(chunk)
                buf.extend(chunk)
                # a packet is complete once the NEXT magic shows up
                while True:
                    nxt = buf.find(MAGIC, 1)
                    if nxt < 0:
                        break
                    print_packet(n, bytes(buf[:nxt]))
                    n += 1
                    del buf[:nxt]

    except serial.SerialException as exc:
        print(f"Serial error: {exc}")
        print(f"Check that the device is connected, {PORT} is correct, "
              "and no other program is using the port.")
    except KeyboardInterrupt:
        print("\nStopped.")


if __name__ == "__main__":
    main()
