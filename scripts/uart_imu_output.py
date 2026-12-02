"""View FPGA camera and IMU packets from a serial port or stdin.

Use --save-pairs DIR and press Space to save the displayed pair. Preview
rotations do not change the saved grayscale images.
"""

import argparse
import math
import os
import struct
import sys
import threading
import time
from collections import deque
from pathlib import Path

from PIL import Image

import numpy as np
import serial
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

PORT = "COM7"
BAUD_RATE = 12_000_000

WIDTH = 160
HEIGHT = 120

ACCEL_FS_SEL = 0           # 0: +/-2 g, 1: +/-4 g, 2: +/-8 g, 3: +/-16 g
ACCEL_SENSITIVITY = {0: 16384.0, 1: 8192.0, 2: 4096.0, 3: 2048.0}[ACCEL_FS_SEL]
ACCEL_RANGE_G = {0: 2, 1: 4, 2: 8, 3: 16}[ACCEL_FS_SEL]

GYRO_SENSITIVITY = 131.0  # LSB per degree/second at +/-250 degrees/second

PLOT_WINDOW = 2000         # number of most recent IMU samples shown
PLOT_INTERVAL_MS = 50      # refresh period (~20 FPS)
FIXED_Y_LIMITS = False     # use the sensor range instead of autoscaling
FPS_AVERAGE = 10           # frames used for the fps estimate

MAGIC = bytes([0xA5, 0x5A, 0xC3, 0x3C])
TYPE_IMU, TYPE_CAM1, TYPE_CAM2 = 0x01, 0x02, 0x03
ROW_BYTES = WIDTH           # Y-ONLY: 1 byte per pixel
IMU_PACKET_BYTES = 4 + 1 + 8 + 12
CAM_PACKET_BYTES = 4 + 1 + 8 + 1 + ROW_BYTES
PACKET_BYTES = {TYPE_IMU: IMU_PACKET_BYTES, TYPE_CAM1: CAM_PACKET_BYTES, TYPE_CAM2: CAM_PACKET_BYTES}
IMU_STRUCT = struct.Struct(">Q6h")   # ts, ax, ay, az, gx, gy, gz
CAM_STRUCT = struct.Struct(">QB")    # frame_ts, row


def y_to_rgb(raw: np.ndarray) -> np.ndarray:
    return np.repeat(raw[..., None], 3, axis=-1)


class Camera:
    """Collects row packets of one camera into frames."""

    def __init__(self):
        self.rows = np.zeros((HEIGHT, ROW_BYTES), dtype=np.uint8)
        self.rows_seen = set()
        self.ts = None                  # frame_ts of the frame being collected
        self.image = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)
        self.last_ts = None             # frame_ts of the last finished frame
        self.last_rows = 0              # rows received for the last finished frame
        self.frames = 0
        self.frame_times = deque(maxlen=FPS_AVERAGE)  # FPGA timestamps of finished frames

    def add_row(self, ts, row, data):
        if self.ts is not None and ts != self.ts:
            self._finish()              # a new frame started, close the old one
        self.ts = ts
        if row < HEIGHT:
            self.rows[row] = np.frombuffer(data, dtype=np.uint8)
            self.rows_seen.add(row)
        if row == HEIGHT - 1:
            self._finish()              # last row, show the frame right away

    def _finish(self):
        if self.ts is None:
            return
        self.image = y_to_rgb(self.rows)
        self.last_ts = self.ts
        self.last_rows = len(self.rows_seen)
        self.frames += 1
        self.frame_times.append(self.ts)
        self.rows_seen = set()
        self.ts = None

    def fps(self):
        t = self.frame_times
        if len(t) < 2 or t[-1] <= t[0]:
            return 0.0
        return (len(t) - 1) / ((t[-1] - t[0]) / 1e6)


class SerialReader(threading.Thread):
    """Read UART packets independently of the plot refresh."""

    def __init__(self, port, max_skew_us=None):
        super().__init__(daemon=True)
        self.port = port
        self.max_skew_us = max_skew_us
        self.pending = {}
        self.pair = None
        self.lock = threading.Lock()
        self.cams = {TYPE_CAM1: Camera(), TYPE_CAM2: Camera()}
        self.imu_samples = deque(maxlen=PLOT_WINDOW)
        self.imu_ts = 0
        self.imu_count = 0
        self.imu_rate_hz = 0.0
        self.stats = {"packets": 0, "skipped": 0, "resyncs": 0}
        self.error = None
        self.running = True

    def parse(self, buf: bytearray):
        """Handle every complete packet in buf (consumes bytes in place)."""
        while True:
            idx = buf.find(MAGIC)
            if idx < 0:
                keep = len(MAGIC) - 1   # the end could be the start of a split magic
                if len(buf) > keep:
                    self.stats["skipped"] += len(buf) - keep
                    del buf[:-keep]
                return
            if idx > 0:
                self.stats["skipped"] += idx
                self.stats["resyncs"] += 1
                del buf[:idx]
            if len(buf) < len(MAGIC) + 1:
                return                  # wait for the type byte
            ptype = buf[len(MAGIC)]
            size = PACKET_BYTES.get(ptype)
            if size is None:            # not a real packet start, skip this magic
                self.stats["skipped"] += 1
                self.stats["resyncs"] += 1
                del buf[:1]
                continue
            if len(buf) < size:
                return                  # wait for the rest of the packet
            body = bytes(buf[len(MAGIC) + 1:size])
            del buf[:size]
            self.stats["packets"] += 1
            if ptype == TYPE_IMU:
                ts, ax, ay, az, gx, gy, gz = IMU_STRUCT.unpack_from(body)
                self.imu_samples.append((ax / ACCEL_SENSITIVITY, ay / ACCEL_SENSITIVITY,
                                         az / ACCEL_SENSITIVITY, gx / GYRO_SENSITIVITY,
                                         gy / GYRO_SENSITIVITY, gz / GYRO_SENSITIVITY))
                self.imu_ts = ts
                self.imu_count += 1
            else:
                ts, row = CAM_STRUCT.unpack_from(body)
                cam = self.cams[ptype]
                count = cam.frames
                cam.add_row(ts, row, body[CAM_STRUCT.size:])
                if self.max_skew_us is not None and cam.frames != count and cam.last_rows == HEIGHT:
                    self.pending[ptype] = (cam.image, cam.fps(), cam.last_ts, cam.last_rows, cam.frames)
                    if len(self.pending) == 2:
                        delta = self.pending[TYPE_CAM1][2] - self.pending[TYPE_CAM2][2]
                        if abs(delta) <= self.max_skew_us:
                            self.pair = self.pending
                            self.pending = {}
                        else:
                            del self.pending[TYPE_CAM1 if delta < 0 else TYPE_CAM2]

    def consume(self, read_chunk):
        buf = bytearray()
        last_t, last_imu = time.perf_counter(), 0
        while self.running:
            chunk = read_chunk()
            if not chunk and self.port is None:
                print("UART input ended")
                return
            if not chunk:
                continue
            buf.extend(chunk)
            with self.lock:
                self.parse(buf)
                now = time.perf_counter()
                if now - last_t >= 1.0:
                    self.imu_rate_hz = (self.imu_count - last_imu) / (now - last_t)
                    last_t, last_imu = now, self.imu_count

    def run(self):
        try:
            if self.port is None:
                self.consume(lambda: os.read(sys.stdin.fileno(), 65536))
            else:
                with serial.Serial(self.port, BAUD_RATE, timeout=0.1) as port:
                    port.reset_input_buffer()
                    print(f"Listening on {self.port} at {BAUD_RATE} baud (8N1).")
                    self.consume(lambda: port.read(port.in_waiting or 1))
        except OSError as exc:
            self.error = exc
            print(f"UART input error: {exc}")

    def snapshot(self):
        with self.lock:
            cams = {ptype: (cam.image, cam.fps(), cam.last_ts, cam.last_rows, cam.frames)
                    for ptype, cam in self.cams.items()}
            return cams, self.pair, list(self.imu_samples), self.imu_ts, dict(self.stats)


def cam_label(fps, ts, rows, frames):
    if ts is None:
        return "waiting for frames..."
    return f"{fps:5.1f} fps  |  t = {ts / 1e6:9.3f} s  |  rows {rows}/{HEIGHT}  |  frames {frames}"


def save_pair(root, left, right):
    root.mkdir(parents=True, exist_ok=True)
    number = 1
    while True:
        directory = root / f"pair-{number:02d}"
        try:
            directory.mkdir()
            break
        except FileExistsError:
            number += 1
    try:
        for name, frame in (("left", left), ("right", right)):
            Image.fromarray(frame[0][:, :, 0]).save(directory / f"{name}.png")
        (directory / "timestamps.csv").write_text(f"left_us,right_us\n{left[2]},{right[2]}\n")
    except OSError:
        for name in ("left.png", "right.png", "timestamps.csv"):
            (directory / name).unlink(missing_ok=True)
        directory.rmdir()
        raise
    return directory


def main():
    parser = argparse.ArgumentParser(description="View FPGA cameras and IMU measurements")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--port", default=PORT)
    source.add_argument("--stdin", action="store_const", const=None, dest="port",
                        help="read raw UART bytes from standard input")
    parser.add_argument("--save-pairs", type=Path, metavar="DIR",
                        help="press space in the camera window to save the displayed pair")
    parser.add_argument("--swap", action="store_true", help="use camera 2 as the left camera")
    for side in ("left", "right"):
        parser.add_argument(f"--rotate-{side}", choices=("none", "cw", "ccw"), default="none",
                            help="rotate the preview only")
    parser.add_argument("--max-skew-ms", type=float, default=20)
    args = parser.parse_args()
    if not math.isfinite(args.max_skew_ms) or args.max_skew_ms < 0:
        parser.error("--max-skew-ms must be finite and nonnegative")
    reader = SerialReader(args.port, args.max_skew_ms * 1000 if args.save_pairs else None)
    reader.start()

    cam_fig, (cam1_axis, cam2_axis) = plt.subplots(1, 2, figsize=(12, 5))
    cam_fig.canvas.manager.set_window_title("Cameras")
    left, right = (TYPE_CAM2, TYPE_CAM1) if args.swap else (TYPE_CAM1, TYPE_CAM2)
    turns = {"cw": -1, "ccw": 1, "none": 0}
    rotations = {left: turns[args.rotate_left], right: turns[args.rotate_right]}
    cam_axes = {left: cam1_axis, right: cam2_axis}
    cam_images = {}
    for ptype, name in ((left, "Left"), (right, "Right")):
        axis = cam_axes[ptype]
        axis.set_title(f"{name} (camera {1 if ptype == TYPE_CAM1 else 2})")
        axis.set_xticks([])
        axis.set_yticks([])
        cam_images[ptype] = axis.imshow(np.rot90(np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8), rotations[ptype]))
        axis.set_xlabel(cam_label(0, None, 0, 0), fontsize=9, family="monospace")
    cam_fig.tight_layout()

    imu_fig, (accel_axis, gyro_axis) = plt.subplots(2, 1, sharex=True, figsize=(10, 6))
    imu_fig.canvas.manager.set_window_title("IMU")
    panels = []
    for axis, label, limit in ((accel_axis, "Acceleration [g]", ACCEL_RANGE_G),
                               (gyro_axis, "Angular rate [deg/s]", 250)):
        lines = [axis.plot([], [], label=name)[0] for name in "xyz"]
        panels.append((axis, lines))
        axis.set_ylabel(label)
        axis.set_ylim(-limit, limit)
        axis.grid(True, alpha=0.3)
        axis.legend(loc="upper left", ncols=3)
    accel_axis.set_title("IMU sensor axes")
    gyro_axis.axhline(0, color="gray", linewidth=0.7)
    gyro_axis.set_xlim(0, PLOT_WINDOW)
    imu_fig.tight_layout()

    displayed_pair = None
    saved_pair = None

    def capture(event):
        nonlocal saved_pair
        if event.key != " " or displayed_pair is None or displayed_pair is saved_pair:
            return
        try:
            directory = save_pair(args.save_pairs, displayed_pair[left], displayed_pair[right])
        except OSError as exc:
            print(f"Cannot save pair: {exc}")
            return
        saved_pair = displayed_pair
        print(f"Saved {directory}")

    if args.save_pairs:
        cam_fig.canvas.mpl_connect("key_press_event", capture)
        cam_fig.suptitle("Waiting for a complete stereo pair")

    def update(_):
        nonlocal displayed_pair
        cams, pair, samples, imu_ts, stats = reader.snapshot()

        if pair is not None:
            cams = pair
            if displayed_pair is None:
                cam_fig.suptitle("Latest matched pair: press Space to save")
            displayed_pair = pair

        for ptype, (image, fps, ts, rows, frames) in cams.items():
            cam_images[ptype].set_data(np.rot90(image, rotations[ptype]))
            cam_axes[ptype].set_xlabel(cam_label(fps, ts, rows, frames), fontsize=9, family="monospace")
        cam_fig.canvas.draw_idle()  # the cameras window isn't driven by the animation

        if samples:
            values = np.asarray(samples)
            for (axis, lines), data in zip(panels, np.hsplit(values, 2)):
                for line, trace in zip(lines, data.T):
                    line.set_data(range(len(samples)), trace)
                if not FIXED_Y_LIMITS:
                    lo, hi = data.min(), data.max()
                    if axis is gyro_axis:
                        lo, hi = min(0, lo), max(0, hi)
                    pad = max(0.05, 0.1 * (hi - lo))
                    axis.set_ylim(lo - pad, hi + pad)
        status = "SERIAL ERROR" if reader.error else f"{reader.imu_rate_hz:5.0f} Hz"
        gyro_axis.set_xlabel(f"{status}  |  t = {imu_ts / 1e6:9.3f} s  |  "
                            f"packets {stats['packets']:,}  resyncs {stats['resyncs']}",
                            fontsize=9, family="monospace")

    # retain the animation while both windows are open
    _anim = FuncAnimation(imu_fig, update, interval=PLOT_INTERVAL_MS, cache_frame_data=False)

    closing = False

    def close_other_window(event):
        nonlocal closing
        if closing:
            return
        closing = True
        reader.running = False
        plt.close(imu_fig if event.canvas is cam_fig.canvas else cam_fig)

    for fig in (cam_fig, imu_fig):
        fig.canvas.mpl_connect("close_event", close_other_window)

    try:
        plt.show()   # close a window (or Ctrl+C) to stop
    except KeyboardInterrupt:
        pass
    finally:
        reader.running = False
        reader.join(timeout=1)
        s = reader.stats
        print(f"\nStopped. Packets: {s['packets']}  Resyncs: {s['resyncs']}  "
              f"Bytes skipped: {s['skipped']}")


if __name__ == "__main__":
    main()
