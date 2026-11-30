"""
Live viewer for the FPGA UART stream: camera 1, camera 2 and the IMU accelerometer.

Packets (see fpga/rtl/uart_controller.v, all multi-byte fields MSB first):
    IMU: MAGIC(4) | 0x01 | imu_ts(8) | accel x/y/z, gyro x/y/z (6 x int16)  = 25 bytes
    CAM: MAGIC(4) | 0x02 (cam1) / 0x03 (cam2) | frame_ts(8) | row(1) | row pixels  = 174 bytes
        - one packet per image row, rows of the same frame share frame_ts
        - Y-ONLY: row pixels are the Y (brightness) byte of each pixel, so images are grayscale
    MAGIC = A5 5A C3 3C, timestamps are microseconds since FPGA reset

Windows:
    Cameras: camera 1 | camera 2 side by side, fps / timestamp / rows below each image
    IMU: accelerometer plot

ICM-20948 conversion (datasheet DS-000189 v1.5, Tables 1 & 2):
    accel [g] = ACCEL_OUT / Accel_Sensitivity

Requirements: pyserial, matplotlib, numpy
"""

import struct
import threading
import time
from collections import deque

import numpy as np
import serial
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

PORT = "COM7"
BAUD_RATE = 12_000_000

# --- Image settings: must match the FPGA ---
WIDTH = 160
HEIGHT = 120

# --- IMU settings: must match what the FPGA writes to the ICM-20948 ---
ACCEL_FS_SEL = 0           # 0: ±2 g, 1: ±4 g, 2: ±8 g, 3: ±16 g
ACCEL_SENSITIVITY = {0: 16384.0, 1: 8192.0, 2: 4096.0, 3: 2048.0}[ACCEL_FS_SEL]
ACCEL_RANGE_G = {0: 2, 1: 4, 2: 8, 3: 16}[ACCEL_FS_SEL]

# --- Plot settings ---
PLOT_WINDOW = 2000         # number of most recent IMU samples shown
PLOT_INTERVAL_MS = 50      # refresh period (~20 FPS)
FIXED_Y_LIMITS = False     # True: y axis fixed to ±full-scale; False: autoscale
FPS_AVERAGE = 10           # frames used for the fps estimate

# --- Protocol ---
MAGIC = bytes([0xA5, 0x5A, 0xC3, 0x3C])
TYPE_IMU, TYPE_CAM1, TYPE_CAM2 = 0x01, 0x02, 0x03
ROW_BYTES = WIDTH           # Y-ONLY: 1 byte per pixel
IMU_PACKET_BYTES = 4 + 1 + 8 + 12
CAM_PACKET_BYTES = 4 + 1 + 8 + 1 + ROW_BYTES
PACKET_BYTES = {TYPE_IMU: IMU_PACKET_BYTES, TYPE_CAM1: CAM_PACKET_BYTES, TYPE_CAM2: CAM_PACKET_BYTES}
IMU_STRUCT = struct.Struct(">Q6h")   # ts, ax, ay, az, gx, gy, gz
CAM_STRUCT = struct.Struct(">QB")    # frame_ts, row


def y_to_rgb(raw: np.ndarray) -> np.ndarray:
    """(HEIGHT, WIDTH) uint8 Y (brightness) -> (HEIGHT, WIDTH, 3) uint8 gray RGB."""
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
    """Reads and parses the serial port in the background so the plot never stalls the UART."""

    def __init__(self):
        super().__init__(daemon=True)
        self.lock = threading.Lock()
        self.cams = {TYPE_CAM1: Camera(), TYPE_CAM2: Camera()}
        self.ax = deque(maxlen=PLOT_WINDOW)
        self.ay = deque(maxlen=PLOT_WINDOW)
        self.az = deque(maxlen=PLOT_WINDOW)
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
                ts, ax, ay, az, *_gyro = IMU_STRUCT.unpack_from(body)  # gyro not plotted
                self.ax.append(ax / ACCEL_SENSITIVITY)
                self.ay.append(ay / ACCEL_SENSITIVITY)
                self.az.append(az / ACCEL_SENSITIVITY)
                self.imu_ts = ts
                self.imu_count += 1
            else:
                ts, row = CAM_STRUCT.unpack_from(body)
                self.cams[ptype].add_row(ts, row, body[CAM_STRUCT.size:])

    def run(self):
        buf = bytearray()
        last_t, last_imu = time.perf_counter(), 0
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
                print(f"Listening on {PORT} at {BAUD_RATE} baud (8N1).")
                while self.running:
                    chunk = ser.read(ser.in_waiting or 1)
                    if not chunk:
                        continue
                    buf.extend(chunk)
                    with self.lock:
                        self.parse(buf)
                        now = time.perf_counter()
                        if now - last_t >= 1.0:
                            self.imu_rate_hz = (self.imu_count - last_imu) / (now - last_t)
                            last_t, last_imu = now, self.imu_count

        except serial.SerialException as exc:
            self.error = exc
            print(f"Serial error: {exc}")
            print(f"Check that the device is connected, {PORT} is correct, "
                  "and no other program is using the port.")

    def snapshot(self):
        """Copy everything the plot needs while holding the lock."""
        with self.lock:
            cams = {}
            for ptype, cam in self.cams.items():
                cams[ptype] = (cam.image.copy(), cam.fps(), cam.last_ts, cam.last_rows, cam.frames)
            return cams, list(self.ax), list(self.ay), list(self.az), self.imu_ts, dict(self.stats)


def cam_label(fps, ts, rows, frames):
    if ts is None:
        return "waiting for frames..."
    return f"{fps:5.1f} fps  |  t = {ts / 1e6:9.3f} s  |  rows {rows}/{HEIGHT}  |  frames {frames}"


def main():
    reader = SerialReader()
    reader.start()

    # cameras window: both feeds side by side, debug text in the x label below each image
    cam_fig, (cam1_axis, cam2_axis) = plt.subplots(1, 2, figsize=(12, 5))
    cam_fig.canvas.manager.set_window_title("Cameras")
    cam_axes = {TYPE_CAM1: cam1_axis, TYPE_CAM2: cam2_axis}
    cam_images = {}
    for ptype, name in ((TYPE_CAM1, "Camera 1"), (TYPE_CAM2, "Camera 2")):
        axis = cam_axes[ptype]
        axis.set_title(name)
        axis.set_xticks([])
        axis.set_yticks([])
        cam_images[ptype] = axis.imshow(np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8))
        axis.set_xlabel(cam_label(0, None, 0, 0), fontsize=9, family="monospace")
    cam_fig.tight_layout()

    # IMU window: accelerometer plot
    imu_fig, imu_axis = plt.subplots(figsize=(10, 4))
    imu_fig.canvas.manager.set_window_title("IMU")
    line_x, = imu_axis.plot([], [], label="x")
    line_y, = imu_axis.plot([], [], label="y")
    line_z, = imu_axis.plot([], [], label="z")
    imu_axis.set_xlim(0, PLOT_WINDOW)
    imu_axis.set_ylim(-ACCEL_RANGE_G, ACCEL_RANGE_G)
    imu_axis.set_ylabel("accel [g]")
    imu_axis.grid(True, alpha=0.3)
    imu_axis.legend(loc="upper left")
    imu_axis.set_title("IMU")
    imu_fig.tight_layout()

    def update(_):
        cams, ax, ay, az, imu_ts, stats = reader.snapshot()

        for ptype, (image, fps, ts, rows, frames) in cams.items():
            cam_images[ptype].set_data(image)
            cam_axes[ptype].set_xlabel(cam_label(fps, ts, rows, frames), fontsize=9, family="monospace")
        cam_fig.canvas.draw_idle()  # the cameras window isn't driven by the animation

        xs = range(len(ax))
        line_x.set_data(xs, ax)
        line_y.set_data(xs, ay)
        line_z.set_data(xs, az)
        if ax and not FIXED_Y_LIMITS:
            lo = min(min(ax), min(ay), min(az))
            hi = max(max(ax), max(ay), max(az))
            pad = max(0.05, 0.1 * (hi - lo))
            imu_axis.set_ylim(lo - pad, hi + pad)
        status = "SERIAL ERROR" if reader.error else f"{reader.imu_rate_hz:5.0f} Hz"
        imu_axis.set_xlabel(f"{status}  |  t = {imu_ts / 1e6:9.3f} s  |  "
                            f"packets {stats['packets']:,}  resyncs {stats['resyncs']}",
                            fontsize=9, family="monospace")

    # one timer (on the IMU window) refreshes both windows
    # keep a reference, otherwise the animation gets garbage collected
    _anim = FuncAnimation(imu_fig, update, interval=PLOT_INTERVAL_MS, cache_frame_data=False)

    # closing either window closes both and stops the script
    for fig in (cam_fig, imu_fig):
        fig.canvas.mpl_connect("close_event", lambda _event: plt.close("all"))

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
