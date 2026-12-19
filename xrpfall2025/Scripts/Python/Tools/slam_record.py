"""
slam_record.py

Records a mapping drive for fusion_slam_build_map.py: everything laptop_fusion.py
sends to TWIN_TAP_PORT (6006), with arrival times on this laptop's clock:
    sensor      every XRP packet (encoders with the inputs, and IMU)
    detections  every tag in view in each camera frame, as the detector saw it
    config      fusion's settings
    camera      how the camera sits on the kart
No overhead camera is needed.

How to drive a mapping run:
  1. Put the kart at the start, facing the start tag, and keep it still.
  2. Start the game (or laptop_fusion.py), then this script.
  3. Drive the track, passing every tag, ideally from more than one side.
  4. Finish back at the start, facing the start tag again, and stop.
  5. Ctrl+C here.
The map's origin is where the kart was when this script started: (0, 0),
facing +y, as fusion assumes. So start it with the kart at the start, and don't
move the kart by hand while recording.

Usage:
    python Scripts/Python/Tools/slam_record.py                    # saves to runs/slam_<date>_<time>
    python Scripts/Python/Tools/slam_record.py --out runs/lap2
"""

import argparse
import json
import os
import signal
import socket
import sys
import time

TWIN_TAP_PORT = 6006       # TWIN_TAP_PORT in fusion_config.py


def main():
    ap = argparse.ArgumentParser(description="Record a mapping drive for fusion_slam_build_map.py")
    ap.add_argument("--port", type=int, default=TWIN_TAP_PORT, help="fusion's TWIN_TAP_PORT")
    ap.add_argument("--out", help="run folder (default runs/slam_<date>_<time>)")
    args = ap.parse_args()

    # stopped any other way than Ctrl+C (the window closed, kill): still save properly
    def _stop(signum, frame):
        raise KeyboardInterrupt
    for sig in (signal.SIGTERM, getattr(signal, "SIGHUP", None)):
        if sig is not None:
            try:
                signal.signal(sig, _stop)
            except (ValueError, OSError):
                pass

    out_dir = args.out or os.path.join("runs", time.strftime("slam_%Y%m%d_%H%M%S"))
    os.makedirs(out_dir, exist_ok=True)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
    except OSError:
        pass
    try:
        sock.bind(("127.0.0.1", args.port))
    except OSError:
        raise SystemExit("UDP {} is in use (is twin_record.py running?)".format(args.port))
    sock.settimeout(0.2)

    counts, tag_counts = {}, {}
    have_camera = have_config = False
    t_start = time.time()
    last_print = 0.0
    last_rate = (t_start, 0)
    print("[SLAM] Recording to {} (Ctrl+C to stop)".format(out_dir))
    with open(os.path.join(out_dir, "events.jsonl"), "w", buffering=1 << 16) as f:
        try:
            while True:
                try:
                    data, _ = sock.recvfrom(65536)
                    ev = json.loads(data.decode())
                except socket.timeout:
                    ev = None
                except (ValueError, UnicodeDecodeError):
                    continue
                if ev is not None:
                    f.write(json.dumps(ev) + "\n")
                    k = ev.get("kind")
                    counts[k] = counts.get(k, 0) + 1
                    if k == "detections":
                        for tg in ev.get("tags", []):
                            tag_counts[tg["id"]] = tag_counts.get(tg["id"], 0) + 1
                    elif k == "camera":
                        have_camera = True
                    elif k == "config":
                        have_config = True
                now = time.time()
                if now - last_print >= 1.0:
                    last_print = now
                    n = counts.get("sensor", 0)
                    rate = (n - last_rate[1]) / max(now - last_rate[0], 1e-3)
                    last_rate = (now, n)
                    seen = " ".join("{}:{}".format(k, v) for k, v in sorted(tag_counts.items())) or "none yet"
                    warn = ""
                    if n == 0:
                        warn = "  (no packets: is laptop_fusion.py running?)"
                    elif not (have_camera and have_config):
                        warn = "  (waiting for fusion's settings; an old laptop_fusion.py?)"
                    sys.stdout.write("\r[SLAM] {:5.0f} s  {:4.0f} packets/s  tag sightings {}{}   ".format(
                        now - t_start, rate, seen, warn))
                    sys.stdout.flush()
        except KeyboardInterrupt:
            pass
    meta = {"started": t_start, "stopped": time.time(), "counts": counts,
            "tag_sightings": {str(k): v for k, v in tag_counts.items()}}
    with open(os.path.join(out_dir, "meta.json"), "w") as f:
        json.dump(meta, f, indent=2)
    print("\n[SLAM] Saved {} ({} packets, {} frames with tags, tags seen: {})".format(
        out_dir, counts.get("sensor", 0), counts.get("detections", 0), sorted(tag_counts) or "none"))
    if not counts.get("detections"):
        print("[SLAM] No tag detections were recorded: is this the laptop_fusion.py that sends them?")


if __name__ == "__main__":
    main()
