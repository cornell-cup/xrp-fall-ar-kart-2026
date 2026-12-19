"""
steering_check.py

Measures the steering straight from a recording's raw XRP data, with no EKF
and no model fitting in between: while the servo holds an angle, how sharply
does the kart actually turn?

    turn rate    from the IMU heading (its change over each encoder interval,
                 on the XRP's own clock, times GYRO_SCALE)
    speed        from the encoders (wheel speed, corrected for TURN_SLIP)
    curvature    turn rate / speed  ->  front-wheel angle = atan(curvature * WHEELBASE)

Then, per servo angle, the median wheel angle, and the best fit of
    wheel angle = STEER_SIGN * ratio * (servo - SERVO_CENTER_DEG)
with its own ratio on each side: the servo angle that drives straight, and
STEER_RATIO_LEFT / STEER_RATIO_RIGHT.

Use it to check what the fit in twin_replay.py finds: if both agree, trust them;
if this disagrees, the fit was compensating for something else (often heading:
GYRO_SCALE, or an EKF that trusts the IMU too little).

Only stretches where the servo held still and the kart was moving count, so
record some steady turns at several servo angles each way, and some straights.

Usage:
    python Scripts/Python/Tools/steering_check.py runs/run_20261124_220848
    python Scripts/Python/Tools/steering_check.py RUN --gyro-scale 1.017      # if not in the recording's settings
"""

import argparse
import json
import math
import os
from collections import Counter

import numpy as np


def main():
    ap = argparse.ArgumentParser(description="Measure the steering from a recording's IMU and encoders")
    ap.add_argument("run", help="run folder from twin_record.py")
    ap.add_argument("--gyro-scale", type=float, help="default: the recording's GYRO_SCALE")
    ap.add_argument("--turn-slip", type=float, help="default: the recording's TURN_SLIP (0 if absent)")
    ap.add_argument("--wheelbase", type=float, help="default: the recording's WHEELBASE")
    ap.add_argument("--min-speed", type=float, default=0.08, help="ignore slower than this, m/s (default %(default)s)")
    ap.add_argument("--steady", type=int, default=3,
                    help="servo must have held for this many encoder packets (default %(default)s)")
    args = ap.parse_args()

    cfg, enc, imu, ips = {}, [], [], Counter()
    with open(os.path.join(args.run, "events.jsonl")) as f:
        for line in f:
            try:
                ev = json.loads(line)
            except ValueError:
                continue
            if ev.get("kind") == "config" and not cfg:
                cfg = ev["config"]
            elif ev.get("kind") == "sensor":
                p = ev["text"].split(",")
                try:
                    if p[0] == "ENC" and len(p) == 7:
                        enc.append((ev["ip"], int(p[1]), int(p[2]), float(p[3]), float(p[4]), float(p[5]), float(p[6])))
                        ips[ev["ip"]] += 1
                    elif p[0] == "IMU" and len(p) == 4:
                        imu.append((ev["ip"], int(p[1]), int(p[2]), float(p[3])))
                except ValueError:
                    pass
    if not enc or not imu:
        raise SystemExit("No ENC / IMU packets in the recording")
    ip = ips.most_common(1)[0][0]          # the XRP fusion followed
    enc = sorted({e[1]: e for e in enc if e[0] == ip}.values(), key=lambda e: e[1])
    imu = sorted({e[1]: e for e in imu if e[0] == ip}.values(), key=lambda e: e[1])

    gyro = args.gyro_scale if args.gyro_scale is not None else cfg.get("GYRO_SCALE", 1.0)
    slip = args.turn_slip if args.turn_slip is not None else cfg.get("TURN_SLIP", 0.0)
    L = args.wheelbase if args.wheelbase is not None else cfg.get("WHEELBASE", 0.13643)
    r = cfg.get("WHEEL_RADIUS", 0.0393)
    W = cfg.get("CAR_WIDTH", 0.11928)
    sign = cfg.get("STEER_SIGN", 1.0)
    print("Settings used: GYRO_SCALE {:.4f}, TURN_SLIP {:.3f}, WHEELBASE {:.4f} m, WHEEL_RADIUS {:.5f} m, "
          "STEER_SIGN {:+.0f}".format(gyro, slip, L, r, sign))

    # IMU heading on the XRP's clock, unwrapped, turns scaled by GYRO_SCALE
    imu_ms = np.array([e[2] for e in imu], float)
    head = np.unwrap(np.array([e[3] for e in imu]))
    head = head[0] + gyro * (head - head[0])

    samples = []    # (servo deg, wheel angle rad)
    for k in range(args.steady, len(enc)):
        a, b = enc[k - 1], enc[k]
        if b[1] != a[1] + 1:
            continue                                   # a lost packet in between
        dt = (b[2] - a[2]) / 1000.0
        if dt <= 0 or dt > 0.2:
            continue
        servo = a[6]                                   # what the XRP applied during this interval
        if any(abs(enc[j][6] - servo) > 0.5 for j in range(k - args.steady, k)):
            continue                                   # servo still moving
        v_wheel = ((b[3] - a[3]) + (b[4] - a[4])) / 2 * 2 * math.pi * r / dt
        if v_wheel < args.min_speed or a[2] < imu_ms[0] or b[2] > imu_ms[-1]:
            continue
        yaw = (np.interp(b[2], imu_ms, head) - np.interp(a[2], imu_ms, head)) / dt
        aa = yaw / v_wheel                             # curvature from wheel speed
        denom = 1 - slip * W / 2 * abs(aa)            # corrected for turn slip
        if denom <= 0.2:
            continue
        kappa = aa / denom
        samples.append((servo, math.atan(kappa * L)))
    if len(samples) < 20:
        raise SystemExit("Only {} usable stretches: drive steady turns (servo held still, kart moving)".format(len(samples)))
    s = np.array(samples)
    servo, wheel = s[:, 0], s[:, 1]

    print("\n{} usable stretches. Per servo angle (2 deg bins):".format(len(s)))
    print("  servo   n   wheel angle   turns    implied full circle")
    bins = np.round(servo / 2) * 2
    for b in np.unique(bins):
        w = wheel[bins == b]
        if len(w) < 3:
            continue
        m = float(np.median(w))
        side = "left " if m > 0.005 else ("right" if m < -0.005 else "straight")
        diam = 2 * L / abs(math.tan(m)) if abs(m) > 0.005 else float("inf")
        print("  {:5.0f} {:4d}   {:+7.2f} deg   {:8s} {}".format(
            b, len(w), math.degrees(m), side, "{:.2f} m".format(diam) if diam < 50 else "-"))

    # best centre (grid), with each side's ratio by least squares
    def side_fit(c):
        off = np.radians(servo - c) * sign            # >0: left
        err, ratios = float(np.sum(wheel[np.abs(off) <= 1e-9] ** 2)), []
        for left in (True, False):
            sel = off > 1e-9 if left else off < -1e-9
            if sel.sum() < 5:
                return None
            x, y = off[sel], wheel[sel]
            rr = float(np.dot(x, y) / np.dot(x, x))
            ratios.append(rr)
            err += float(np.sum((y - rr * x) ** 2))
        return err, ratios

    best = None
    for c in np.arange(servo.min(), servo.max(), 0.1):
        res = side_fit(c)
        if res and (best is None or res[0] < best[0]):
            best = (res[0], c, res[1])
    if best is None:
        raise SystemExit("Need steady turns on both sides of the centre to fit it")
    _, c, (rl, rrt) = best
    rms = math.sqrt(best[0] / len(s))
    print("\nBest fit (wheel angle RMS error {:.2f} deg):".format(math.degrees(rms)))
    print("    SERVO_CENTER_DEG  = {:.1f}".format(c))
    print("    STEER_RATIO_LEFT  = {:.4f}".format(rl))
    print("    STEER_RATIO_RIGHT = {:.4f}".format(rrt))
    if not (servo.min() + 1 < c < servo.max() - 1):
        print("  (the centre is at the edge of the servo angles driven: drive both ways to pin it down)")
    if rl < 0 or rrt < 0:
        print("  (a negative ratio: the kart turns the opposite way to what STEER_SIGN says; check STEER_SIGN)")


if __name__ == "__main__":
    main()
