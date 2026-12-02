"""Plot the CSV from live_mapper --imu-trace and summarize a stationary interval."""

import argparse
import sys

import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="?", type=argparse.FileType("r"), default=sys.stdin)
    parser.add_argument("--interval", nargs=2, type=float, metavar=("START_S", "END_S"),
                        help="highlight and summarize a known stationary interval")
    parser.add_argument("--output", help="save the plot instead of opening a window")
    args = parser.parse_args()
    if args.csv.readline().strip() != "elapsed_s,ax,ay,az,at_rest":
        parser.error("expected CSV from live_mapper --imu-trace")
    data = np.loadtxt(args.csv, delimiter=",", ndmin=2)
    if not data.size or data.shape[1] != 5:
        parser.error("expected at least one integrated IMU interval")
    elapsed = data[:, 0]
    fig, (accel, detector) = plt.subplots(2, 1, sharex=True, height_ratios=[3, 1],
                                          figsize=(10, 5), layout="constrained")
    accel.axhline(0, color="gray", linewidth=0.7)
    for i, axis in enumerate("xyz", 1):
        accel.plot(elapsed, data[:, i], label=axis, linewidth=0.8)
    accel.set_ylabel("World acceleration (m/s^2)")
    accel.legend(ncols=3)
    if np.all(data[:, 4] == -1):
        detector.text(0.5, 0.5, "Stop detector disabled", transform=detector.transAxes, ha="center")
        detector.set_yticks([])
    else:
        detector.step(elapsed, data[:, 4], where="post")
        detector.set_yticks([0, 1], ["Tracking", "Presumed stop"])
        detector.set_ylim(-0.2, 1.2)
    detector.set_xlabel("Seconds since first stream event")
    if args.interval:
        start, end = args.interval
        samples = data[(elapsed >= start) & (elapsed <= end), 1:4]
        if start >= end or not len(samples):
            parser.error("--interval must span recorded samples in increasing time order")
        for panel in (accel, detector):
            panel.axvspan(start, end, color="gray", alpha=0.15)
        print(f"{start:g}-{end:g} s, {len(samples)} samples (m/s^2)")
        for axis, values in zip("xyz", samples.T):
            print(f"{axis}: mean {values.mean():+.4f}, std {values.std():.4f}")
    if args.output:
        fig.savefig(args.output, dpi=150)
    else:
        plt.show()


if __name__ == "__main__":
    main()
