"""Forward raw FPGA UART bytes to stdout for a remote viewer."""

import argparse
import sys

import serial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("device")
    parser.add_argument("--baud", type=int, default=12_000_000)
    args = parser.parse_args()
    with serial.Serial(args.device, args.baud, timeout=0.05) as port:
        port.reset_input_buffer()
        while True:
            data = port.read(4096)
            if data:
                sys.stdout.buffer.write(data)
                sys.stdout.buffer.flush()


if __name__ == "__main__":
    try:
        main()
    except (BrokenPipeError, KeyboardInterrupt):
        pass
    except serial.SerialException as exc:
        raise SystemExit(str(exc))
