"""
ChArUco board calibration for the Pi camera.

Finds the camera's real lens numbers (fx, fy, cx, cy) from views of the printed
ChArUco board (a checkerboard with ArUco markers in the white squares), and
prints the lines to paste into laptop_fusion.py (Camera_params) and
NetworkReceiver.gd (CAM_FX ... CAM_CALIB_H).

Close Godot (and with it fusion) first, so this has the Pi stream to itself.
Uses the same raw frames fusion gets, so don't change the Pi's resolution,
--mode or focus afterwards without calibrating again.

Defaults match our board: 5 x 7 squares, DICT_5X5_50 markers (IDs 0-16),
markers 0.75 of the square. Measure one square with a ruler and pass it in mm
with --square (the lens numbers don't depend on it, only the saved board size).

Run:
    python Scripts/Python/Tools/calibrate_camera.py --square 35
    python Scripts/Python/Tools/calibrate_camera.py --camera rtsp://192.168.0.138:8554/cam

Keys: space save this view (only when enough corners are found, drawn in colour)
      c     calibrate with the saved views (needs at least 10, 15-25 is better)
      u     undo the last saved view
      q/Esc quit

Good views: sharp (hold it still), from many angles - tilted left/right/up/down -
near and far, and in all four corners and edges of the picture, not only the
middle. The edges are where a wide lens bends the most. Unlike a plain
checkerboard, a ChArUco board still counts when part of it is out of the
picture, so push it right into the corners.
"""

import argparse
import json
import os
import threading
import time

# RTSP over TCP so no frame arrives damaged (same option fusion uses)
os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "rtsp_transport;tcp")

import cv2
import numpy as np

# fewest board corners a view needs to be saved
MIN_CORNERS = 8


class LatestFrame:
    """Reads the stream on its own thread and keeps only the newest frame,
    so the preview doesn't fall behind the camera"""

    def __init__(self, source):
        src = int(source) if source.isdigit() else source
        self.cap = cv2.VideoCapture(src, cv2.CAP_FFMPEG) if isinstance(src, str) else cv2.VideoCapture(src)
        if not self.cap.isOpened():
            raise SystemExit(f"Could not open {source} - is fusion or Godot still connected to the Pi?")
        self.frame = None
        self.lock = threading.Lock()
        self.running = True
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while self.running:
            ok, frame = self.cap.read()
            if ok:
                with self.lock:
                    self.frame = frame
            else:
                time.sleep(0.01)

    def get(self):
        with self.lock:
            return None if self.frame is None else self.frame.copy()

    def close(self):
        self.running = False
        self.cap.release()


def make_board(cols, rows, square, marker, dictionary):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
    board = cv2.aruco.CharucoBoard((cols, rows), square, marker, d)
    return board, cv2.aruco.CharucoDetector(board)


def detect(detector, gray):
    """Returns (board corners, their ids, marker corners, marker ids)"""
    corners, ids, marker_corners, marker_ids = detector.detectBoard(gray)
    if ids is not None and len(ids):
        # OpenCV 5 returns these flat (N x 2, N); the drawing code wants N x 1 x 2 and N x 1
        corners = corners.reshape(-1, 1, 2)
        ids = ids.reshape(-1, 1)
    else:
        corners, ids = None, None
    return corners, ids, marker_corners, marker_ids


def calibrate(board, views, size):
    """views: list of (corners, ids) from detect"""
    obj_points, img_points = [], []
    for corners, ids in views:
        obj, img = board.matchImagePoints(corners, ids)
        obj_points.append(obj)
        img_points.append(img)
    rms, K, dist, _, _ = cv2.calibrateCamera(obj_points, img_points, size, None, None)
    return rms, K, dist


def report(rms, K, dist, size, n_views, out_path):
    w, h = size
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    print()
    print("=" * 60)
    print(f"Calibrated from {n_views} views at {w}x{h}")
    print(f"Reprojection error (RMS): {rms:.3f} px   "
          + ("good" if rms < 0.5 else "ok" if rms < 1.0 else "poor - retake sharper views"))
    print(f"Distortion k1 k2 p1 p2 k3: {np.round(dist.ravel(), 4).tolist()}")
    print()
    print("laptop_fusion.py:")
    print(f"Camera_params = [{fx:.3f}, {fy:.3f}, {cx:.3f}, {cy:.3f}]")
    print(f"FRAME_W_DEFAULT = {w}")
    print(f"FRAME_H_DEFAULT = {h}")
    print()
    print("NetworkReceiver.gd:")
    print(f"const CAM_FX: float = {fx:.3f}")
    print(f"const CAM_FY: float = {fy:.3f}")
    print(f"const CAM_CX: float = {cx:.3f}")
    print(f"const CAM_CY: float = {cy:.3f}")
    print(f"const CAM_CALIB_W: float = {w:.1f}")
    print(f"const CAM_CALIB_H: float = {h:.1f}")
    print("=" * 60)

    with open(out_path, "w") as f:
        json.dump({
            "width": w, "height": h, "views": n_views, "rms_px": rms,
            "fx": fx, "fy": fy, "cx": cx, "cy": cy,
            "dist": dist.ravel().tolist(),
        }, f, indent=2)
    print(f"Saved to {out_path}")


def main():
    ap = argparse.ArgumentParser(description="ChArUco calibration for the Pi camera")
    ap.add_argument("--camera", default="rtsp://192.168.0.138:8554/cam",
                    help="stream URL, camera index or video file (default: the Pi)")
    ap.add_argument("--cols", type=int, default=5, help="squares across (default 5)")
    ap.add_argument("--rows", type=int, default=7, help="squares down (default 7)")
    ap.add_argument("--square", type=float, default=35.0, help="square side in mm (default 35)")
    ap.add_argument("--marker", type=float, default=None,
                    help="marker side in mm (default 0.75 of --square)")
    ap.add_argument("--dict", default="DICT_5X5_50", help="ArUco dictionary (default DICT_5X5_50)")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                   "camera_calibration.json"),
                    help="where to save the result (default: next to this script)")
    args = ap.parse_args()

    marker = args.marker if args.marker else args.square * 0.75
    board, detector = make_board(args.cols, args.rows, args.square, marker, args.dict)
    total = (args.cols - 1) * (args.rows - 1)

    stream = LatestFrame(args.camera)
    views, saved_outlines = [], []
    size = None
    window = "Calibration"
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    print(f"Looking for a {args.cols}x{args.rows} ChArUco board ({args.dict}). "
          "space = save view, c = calibrate, q = quit")

    try:
        while True:
            frame = stream.get()
            if frame is None:
                if cv2.waitKey(30) & 0xFF in (ord("q"), 27):
                    break
                continue

            h, w = frame.shape[:2]
            if size is None:
                size = (w, h)
                print(f"Stream is {w}x{h}")
            elif size != (w, h):
                print(f"Stream size changed to {w}x{h} - starting over")
                size, views, saved_outlines = (w, h), [], []

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, marker_corners, marker_ids = detect(detector, gray)
            n = 0 if ids is None else len(ids)
            good = n >= MIN_CORNERS

            view = frame.copy()
            # where saved views already cover the picture, so the gaps are easy to see
            for outline in saved_outlines:
                cv2.polylines(view, [outline], True, (255, 160, 0), 1)
            if marker_ids is not None:
                cv2.aruco.drawDetectedMarkers(view, marker_corners, marker_ids)
            if n:
                cv2.aruco.drawDetectedCornersCharuco(view, corners, ids, (0, 255, 0) if good else (0, 0, 255))

            status = (f"saved {len(views)}  |  corners {n}/{total}  |  "
                      "space save  c calibrate  u undo  q quit")
            cv2.rectangle(view, (0, 0), (w, 34), (0, 0, 0), -1)
            cv2.putText(view, status, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 255, 0) if good else (0, 0, 255), 2)
            cv2.imshow(window, view)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            elif key == ord(" "):
                if not good:
                    print(f"Only {n} corners found, need {MIN_CORNERS}")
                    continue
                views.append((corners, ids))
                saved_outlines.append(cv2.convexHull(corners.reshape(-1, 2).astype(np.int32)))
                print(f"Saved view {len(views)} ({n} corners)")
            elif key == ord("u") and views:
                views.pop(); saved_outlines.pop()
                print(f"Removed last view, {len(views)} left")
            elif key == ord("c"):
                if len(views) < 10:
                    print(f"Need at least 10 views, have {len(views)}")
                    continue
                print("Calibrating...")
                rms, K, dist = calibrate(board, views, size)
                report(rms, K, dist, size, len(views), args.out)
    finally:
        stream.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
