"""Check saved checkerboard pairs or fit a fixed stereo rig using OpenCV 4."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np


def detect(path, rotation, grid):
    image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise ValueError(f"cannot read {path}")
    if rotation != "none":
        code = cv2.ROTATE_90_CLOCKWISE if rotation == "cw" else cv2.ROTATE_90_COUNTERCLOCKWISE
        image = cv2.rotate(image, code)
    found, corners = cv2.findChessboardCornersSB(image, grid, flags=cv2.CALIB_CB_EXHAUSTIVE)
    return image, corners if found else None


def overlay(image, corners):
    scale = 4
    view = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
    view = cv2.cvtColor(view, cv2.COLOR_GRAY2BGR)
    if corners is not None:
        for i, point in enumerate(corners.reshape(-1, 2)):
            x, y = np.rint((point + 0.5) * scale - 0.5).astype(int)
            cv2.circle(view, (x, y), 2, (0, 255, 0), -1)
            cv2.putText(view, str(i), (x + 2, y - 2), cv2.FONT_HERSHEY_SIMPLEX,
                        0.38, (0, 220, 255), 1, cv2.LINE_AA)
    return view


def same_order(left, right, cols):
    # compare both grid directions in the already oriented images
    for index in (cols - 1, -cols):
        a = left[index, 0] - left[0, 0]
        b = right[index, 0] - right[0, 0]
        if a @ b <= 0:
            return False
    return True


def fit(left, right, size, args):
    cols, rows = args.board
    board = np.zeros((rows * cols, 3), np.float32)
    board[:, :2] = np.indices((rows, cols))[::-1].reshape(2, -1).T * args.square_mm / 1000
    objects = [board] * len(left)
    _, kl, dl, _, _ = cv2.calibrateCamera(objects, left, size, None, None)
    _, kr, dr, _, _ = cv2.calibrateCamera(objects, right, size, None, None)
    rms, _, _, _, _, rotation, translation, _, _ = cv2.stereoCalibrate(
        objects, left, right, kl, dl, kr, dr, size, flags=cv2.CALIB_FIX_INTRINSIC)
    rl, rr, pl, pr, q, _, _ = cv2.stereoRectify(
        kl, dl, kr, dr, size, rotation, translation, flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
    if not np.isfinite(rms) or not np.isfinite(q).all():
        raise ValueError("invalid calibration; check the detections and vary the board poses")
    if pr[0, 3] >= 0 or abs(pr[0, 3]) <= abs(pr[1, 3]):
        raise ValueError("expected horizontal, positive disparity; check camera order and rotations")
    print(f"stereo fit RMS: {rms:.3f} px; baseline: {np.linalg.norm(translation):.4f} m")
    matrices = dict(K_left=kl, D_left=dl, K_right=kr, D_right=dr, R=rotation,
                    T_m=translation, R_left=rl, R_right=rr, P_left=pl, P_right=pr, Q=q)
    result = dict(image_size=size, rotate_left=args.rotate_left, rotate_right=args.rotate_right,
                  left_input="left.png", right_input="right.png")
    result.update({key: value.tolist() for key, value in matrices.items()})
    with args.output.open("x") as file:
        json.dump(result, file, indent=2, allow_nan=False)
        file.write("\n")
    print(f"saved {args.output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pairs", nargs="+", type=Path, help="directories with left.png and right.png")
    parser.add_argument("--board", required=True, type=int, nargs=2, metavar=("COLS", "ROWS"),
                        help="inner corners, not squares")
    for side in ("left", "right"):
        parser.add_argument(f"--rotate-{side}", choices=("none", "cw", "ccw"), default="none")
    parser.add_argument("--overlays", type=Path, default=Path("corner-check"),
                        help="directory for numbered detection previews")
    parser.add_argument("--output", type=Path, help="fit calibration and write a new JSON file")
    parser.add_argument("--square-mm", type=float, help="measured square side; required for fitting")
    args = parser.parse_args()
    if min(args.board) < 3:
        parser.error("the board must have at least 3 inner corners per direction")
    if args.output and not (args.square_mm and np.isfinite(args.square_mm) and args.square_mm > 0):
        parser.error("--output requires a positive --square-mm")
    if len({path.resolve() for path in args.pairs}) != len(args.pairs):
        parser.error("a pair directory was supplied more than once")

    left, right = [], []
    size = None
    args.overlays.mkdir(parents=True, exist_ok=True)
    for i, pair in enumerate(args.pairs, 1):
        li, lc = detect(pair / "left.png", args.rotate_left, tuple(args.board))
        ri, rc = detect(pair / "right.png", args.rotate_right, tuple(args.board))
        if li.shape != ri.shape or (size and size != li.shape[::-1]):
            raise ValueError(f"{pair}: inconsistent oriented image sizes")
        size = li.shape[::-1]
        path = args.overlays / f"{i:03d}-{pair.name}.png"
        if not cv2.imwrite(str(path), cv2.hconcat([overlay(li, lc), overlay(ri, rc)])):
            raise OSError(f"cannot write {path}")
        if lc is None or rc is None:
            missing = ", ".join(side for side, c in (("left", lc), ("right", rc)) if c is None)
            status = f"missing grid: {missing}"
        elif not same_order(lc, rc, args.board[0]):
            status = "skipped: corner order differs"
        else:
            left.append(lc)
            right.append(rc)
            status = "usable"
        print(f"{pair}: {status}; preview: {path}")
    print(f"{len(left)}/{len(args.pairs)} usable pairs")
    if args.output:
        if len(left) < 3:
            raise ValueError("too few usable poses to fit; collect 15-25 varied pairs")
        fit(left, right, size, args)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, cv2.error) as error:
        raise SystemExit(str(error))
