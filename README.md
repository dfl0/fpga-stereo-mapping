# FPGA Stereo Mapping

An FPGA captures stereo images and IMU measurements. The mapper estimates depth from stereo disparity and motion from the IMU to build a 3D point cloud.

https://github.com/user-attachments/assets/0d82e04f-4df1-4c8e-8fa3-f8269a5237c8

## Run the sample without hardware

The sample includes 20 stereo pairs and IMU measurements from [TartanAir](samples/ATTRIBUTION). To run it on a computer with a graphical desktop, install CMake 3.16+, C and C++17 compilers, OpenCV 4 or 5 with stereo matching and HighGUI, and VTK with OpenGL rendering. Run from the repository root:

```bash
cmake -S rpi -B rpi/build
cmake --build rpi/build --target tartanair_feed live_mapper

sample=$(mktemp)
rpi/build/tartanair_feed samples/ArchVizTinyHouseDay/Data_easy/P000 0 19 1 > "$sample"
rpi/build/live_mapper --dashboard < "$sample"
```

Replaying from a file lets you arrange the windows without missing frames. Press **Space** in the cloud window to start. Click the left image or depth map to read the median depth of a 7x7 patch in meters. Press **q** in the cloud window to quit.

## Run with hardware

Connect the two OV7670 cameras and the ICM-20948 IMU using the [FPGA pin assignments](fpga/constraints/main.xdc). If the board is not already programmed, use `bash vivado.bash` on the development computer to open the Vivado project, then generate the bitstream and program the board in Vivado.

Connect the board's USB-UART port to the Pi and use its serial device in place of `/dev/ttyUSB1` below. Keep the rig still until you press **Space**: the bridge estimates gravity and gyro bias at startup. If camera 2 was the left camera during calibration, add `--swap` to `uart_bridge`.

**Pi with a desktop:** Install the sample's build dependencies and run both programs on the Pi:

```bash
cmake -S rpi -B rpi/build
cmake --build rpi/build --target uart_bridge live_mapper
rpi/build/uart_bridge /dev/ttyUSB1 --rig rig.json |
  rpi/build/live_mapper --dashboard
```

**Headless Pi:** Build `uart_bridge` on the Pi and `live_mapper` on the viewer computer. Run the pipeline from the viewer computer:

```bash
ssh -T pi@raspberrypi.local \
  'cd ~/repos/fpga-vio && rpi/build/uart_bridge /dev/ttyUSB1 --rig rig.json' |
  rpi/build/live_mapper --dashboard
```

The cameras provide depth but do not correct the IMU trajectory, so the accumulated map can drift as the rig moves.

## Main files

| Path | Purpose |
|---|---|
| [fpga/rtl/](fpga/rtl) | Capture camera rows and IMU samples, timestamp them, and transmit UART packets. |
| [uart_bridge.cpp](rpi/src/uart_bridge.cpp), [stereo_rig.hpp](rpi/src/stereo_rig.hpp) | Pair camera frames, rectify images, align IMU axes, and write the mapper stream. |
| [tartanair_feed.cpp](rpi/src/tartanair_feed.cpp), [samples/](samples) | Produce the same stream from the bundled dataset. |
| [live_mapper.cpp](rpi/src/live_mapper.cpp), [cloud_mapper.cpp](rpi/src/cloud_mapper.cpp) | Consume the stream, estimate pose and depth, and accumulate and display points. |
| [stereo_viewer.cpp](rpi/src/stereo_viewer.cpp) | Inspect a saved stereo pair, disparity, and measured depth without running the mapper. |
| [calibrate_stereo.py](scripts/calibrate_stereo.py), [rig.json](rig.json) | Fit stereo geometry from checkerboard pairs; the supplied result is specific to the demo rig. |

## Calibrate a different rig

**Capture.** Stop `uart_bridge` before opening the serial port. For a headless Pi, install pyserial on the Pi and the [viewer dependencies](requirements.txt) on the viewer computer. Run this on the viewer computer:

```bash
ssh -T pi@raspberrypi.local 'python3 - /dev/ttyUSB1' < scripts/forward_uart.py |
  python3 scripts/uart_imu_output.py --stdin --save-pairs calibration-pairs \
    --rotate-left ccw --rotate-right ccw
```

Choose rotations that make both previews upright; add `--swap` if camera 2 is left. Hold the checkerboard still and fully visible in both views, then press **Space** in the camera window to save a pair. Repeat at different positions and tilts. The saved images are unrotated. For a single capture without a preview, use `uart_bridge --save-pair` instead.

**Fit.** Use Python with NumPy and OpenCV 4. Set the inner-corner count, measured square width, and preview rotations to match your setup. This example uses 4 x 3 inner corners and 25 mm squares. Omit `--output` to inspect the numbered corners without fitting.

```bash
python3 scripts/calibrate_stereo.py calibration-pairs/pair-* --board 4 3 \
  --rotate-left ccw --rotate-right ccw --square-mm 25 --output my-rig.json
```

**Verify.** Capture a separate pair in `check-pair/` with the same camera order:

```bash
cmake --build rpi/build --target stereo_viewer
rpi/build/stereo_viewer check-pair/left.png check-pair/right.png --rig my-rig.json
```

Corresponding features should lie on the same row in the rectified views. Click a textured target in the disparity window and compare its depth with the measured distance. Use the verified file with `uart_bridge --rig my-rig.json`.

Stereo calibration does not determine the IMU orientation. The demo mount maps IMU axes -Y, -X, and -Z to forward, right, and down, respectively. Verify this mapping if the IMU mount changes.
