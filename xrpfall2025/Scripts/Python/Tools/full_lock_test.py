"""
full_lock_test.py

Drives the kart in circles at full lock, left and then right, and works out
from them:
    STEER_RATIO_LEFT / STEER_RATIO_RIGHT   from the turning circles you measure
    GYRO_SCALE                             from how far the IMU says it turned vs the
                                           real number of turns
    the encoders' distance                 vs the real distance round the circles
                                           (a check on ENCODER_PERCENT_OFFSET / WHEEL_RADIUS)

It talks to the XRP directly, sending the same gamepad packets the game does,
and reads its ENC / IMU packets. So close the game and laptop_fusion.py first
(they use the same ports), and keep the gamepad down.

For each side:
  1. Put the kart where it has room for a ~0.6 m circle, and mark where the
     middle of its rear axle is and which way it faces (tape on the floor).
  2. Press Enter: the servo goes to full lock, then the kart drives until the
     IMU says it has turned TURNS full circles, then stops.
  3. Type the diameter of the circle the middle of the rear axle drove, in
     metres. (Easier to measure: the outer rear wheel's track; type it as e.g.
     "o0.66" and the track width is taken off.)
  4. Type how far past its starting direction the kart ended up, in degrees
     (+ = turned further than where it started, - = short of it), or just
     press Enter to skip. This is what measures GYRO_SCALE: the IMU stopped it
     after exactly TURNS circles by its own count.

Settings (defaults match laptop_fusion.py / xrp_raw_sensors.py):
    --center 100        STEER_CENTER_DEG on the XRP
    --range 60          STEER_RANGE_DEG on the XRP (full lock = centre +- this)
    --throttle 0.35     slow enough not to slip much
    --turns 3           full circles per side

Usage:
    python Scripts/Python/Tools/full_lock_test.py
    python Scripts/Python/Tools/full_lock_test.py --turns 2 --throttle 0.3

Ctrl+C stops the kart at any time.
"""

import argparse
import json
import math
import socket
import threading
import time

SENSOR_PORT = 5005      # the XRP's ENC / IMU packets
GAMEPAD_PORT = 4002     # the XRP listens for gamepad packets here
GAMEPAD_HZ = 50         # the XRP stops if it hears nothing for 300 ms


def gamepad_bytes(throttle, steer, seq):
    """A gamepad packet as the game sends it. On the XRP: throttle = -(byte/127.5 - 1),
    steering = -(byte/127.5 - 1), where steering +1 = servo at centre + range."""
    def byte(v):
        return int(round(max(0.0, min(255.0, (1.0 - v) * 127.5))))
    return bytes([0x55, 0x06, 1, byte(throttle), 2, byte(steer), 3, seq & 0xFF])


class Kart:
    """Sends gamepad packets continuously, and keeps the latest sensor readings."""

    def __init__(self, ip):
        self.ip = ip
        self.throttle = 0.0
        self.steer = 0.0
        self.running = True
        self.lock = threading.Lock()
        self.send_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.heading_unwrapped = None   # IMU heading, unwrapped, radians
        self.last_heading = None
        self.enc = None                 # (total_l, total_r) revolutions
        self.enc_time = 0.0
        self.servo = None
        self.packets = 0

    def set(self, throttle, steer):
        with self.lock:
            self.throttle, self.steer = throttle, steer

    def sender(self):
        seq = 0
        while self.running:
            with self.lock:
                pkt = gamepad_bytes(self.throttle, self.steer, seq)
            try:
                self.send_sock.sendto(pkt, (self.ip, GAMEPAD_PORT))
            except OSError:
                pass
            seq += 1
            time.sleep(1.0 / GAMEPAD_HZ)
        # stop, several times in case one is lost
        for i in range(10):
            try:
                self.send_sock.sendto(gamepad_bytes(0.0, 0.0, seq + i), (self.ip, GAMEPAD_PORT))
            except OSError:
                pass
            time.sleep(0.02)

    def on_packet(self, text):
        p = text.split(",")
        try:
            if p[0] == "IMU" and len(p) == 4:
                h = float(p[3])
                with self.lock:
                    if self.last_heading is None:
                        self.heading_unwrapped = h
                    else:
                        d = (h - self.last_heading + math.pi) % (2 * math.pi) - math.pi
                        self.heading_unwrapped += d
                    self.last_heading = h
                    self.packets += 1
            elif p[0] == "ENC" and len(p) == 7:
                with self.lock:
                    self.enc = (float(p[3]), float(p[4]))
                    self.servo = float(p[6])
                    self.enc_time = time.time()
                    self.packets += 1
        except ValueError:
            pass

    def read(self):
        with self.lock:
            return self.heading_unwrapped, self.enc, self.servo


def find_xrp(sock, timeout=10.0):
    print("Listening for the XRP's sensor packets on UDP {} ...".format(SENSOR_PORT))
    end = time.time() + timeout
    while time.time() < end:
        try:
            data, addr = sock.recvfrom(256)
        except socket.timeout:
            continue
        if data.startswith(b"ENC,") or data.startswith(b"IMU,"):
            return addr[0]
    return None


def wait_still(kart, seconds=1.0, timeout=5.0):
    """Waits until the encoders haven't changed for `seconds`."""
    end = time.time() + timeout
    _, last, _ = kart.read()
    still_since = time.time()
    while time.time() < end:
        time.sleep(0.05)
        _, enc, _ = kart.read()
        if enc != last:
            last, still_since = enc, time.time()
        elif time.time() - still_since >= seconds:
            return


def ask_float(prompt, allow_empty=False, prefix=None):
    while True:
        s = input(prompt).strip()
        if not s and allow_empty:
            return None, False
        outer = False
        if prefix and s.lower().startswith(prefix):
            outer, s = True, s[len(prefix):]
        try:
            return float(s), outer
        except ValueError:
            print("  (a number, please)")


def run_side(kart, side, args):
    steer = 1.0 if side == "left" else -1.0   # +1 = servo at centre + range = left (STEER_SIGN +1)
    servo_target = args.center + steer * args.range
    input("\n--- {} ---  Place the kart, mark the middle of its rear axle and its heading, "
          "then press Enter to drive {} circles {}.".format(side.upper(), args.turns, side))

    kart.set(0.0, steer)                     # servo to full lock first, standing still
    time.sleep(0.6)
    h0, enc0, servo = kart.read()
    if h0 is None or enc0 is None:
        raise SystemExit("No IMU / encoder packets from the XRP")
    if servo is not None and abs(servo - servo_target) > 2:
        print("  (the XRP reports servo {:.1f}, expected {:.1f}: check --center / --range)".format(servo, servo_target))
    target = args.turns * 2 * math.pi
    t0 = time.time()
    kart.set(args.throttle, steer)
    print("  driving...", end="", flush=True)
    last_print = 0
    while True:
        time.sleep(0.01)
        h, enc, _ = kart.read()
        turned = abs(h - h0)
        if turned >= target:
            break
        if time.time() - t0 > args.timeout:
            kart.set(0.0, 0.0)
            raise SystemExit("\n  Timed out after {:.0f} s having turned {:.0f} deg: is the kart moving "
                             "and the IMU working?".format(args.timeout, math.degrees(turned)))
        if time.time() - last_print > 1.0:
            last_print = time.time()
            print(" {:.0f}deg".format(math.degrees(turned)), end="", flush=True)
    kart.set(0.0, steer)                     # stop, still at full lock (so it coasts on the circle)
    t_drive = time.time() - t0
    wait_still(kart)
    h1, enc1, _ = kart.read()
    kart.set(0.0, 0.0)
    imu_turned = abs(h1 - h0)
    dist_enc = ((enc1[0] - enc0[0]) + (enc1[1] - enc0[1])) / 2 * 2 * math.pi * args.wheel_radius
    print("\n  stopped after {:.1f} s: IMU turned {:.1f} deg, encoders drove {:.3f} m".format(
        t_drive, math.degrees(imu_turned), dist_enc))

    d, outer = ask_float("  Diameter of the circle the middle of the rear axle drove, m "
                         "(or 'o' + the outer rear wheel's track, e.g. o0.66): ", prefix="o")
    if outer:
        d -= args.track
        print("  -> rear axle centre: {:.3f} m".format(d))
    over, _ = ask_float("  How far past its starting direction did it end up, degrees "
                        "(+ further, - short; Enter to skip): ", allow_empty=True)
    return {"side": side, "servo": servo_target, "diameter_m": d, "imu_turned_deg": math.degrees(imu_turned),
            "overshoot_deg": over, "encoder_distance_m": dist_enc, "turns": args.turns,
            "throttle": args.throttle}


def report(results, args):
    L = args.wheelbase
    lock = math.radians(args.range)
    print("\n================ Results ================")
    ratios, gyro, enc_scale = {}, [], []
    for r in results:
        R = r["diameter_m"] / 2
        wheel = math.atan(L / R)
        ratios[r["side"]] = wheel / lock
        line = "{:5s}: circle {:.3f} m -> front wheels at {:.1f} deg -> steer ratio {:.4f}".format(
            r["side"], r["diameter_m"], math.degrees(wheel), ratios[r["side"]])
        if r["overshoot_deg"] is not None:
            # what it really turned: whole circles, plus where it ended up past the
            # start (that includes any coasting after the stop, as imu_turned does)
            true_deg = r["turns"] * 360.0 + r["overshoot_deg"]
            g = true_deg / r["imu_turned_deg"]
            gyro.append(g)
            true_dist = R * math.radians(true_deg)
            enc_scale.append(true_dist / r["encoder_distance_m"])
            line += "\n       really turned {:.1f} deg (IMU said {:.1f}) -> gyro scale {:.4f}; " \
                    "drove {:.3f} m (encoders said {:.3f}) -> encoders x{:.4f}".format(
                        true_deg, r["imu_turned_deg"], g, true_dist, r["encoder_distance_m"], enc_scale[-1])
        print(line)

    print("\nFor laptop_fusion.py:")
    if "left" in ratios:
        print("    STEER_RATIO_LEFT = {:.4f}".format(ratios["left"]))
    if "right" in ratios:
        print("    STEER_RATIO_RIGHT = {:.4f}".format(ratios["right"]))
    if gyro:
        print("    GYRO_SCALE = {:.4f}".format(sum(gyro) / len(gyro)))
    if ratios:
        mean = sum(ratios.values()) / len(ratios)
        d_mean = 2 * L / math.tan(mean * lock)
        print("\nFor xrp_raw_sensors.py (the differential uses one ratio, the average):")
        print("    FULL_LOCK_TURN_DIAMETER_M = {:.4f}".format(d_mean))
        print("    FULL_LOCK_SERVO_DEG = {:.1f}".format(args.range))
    if enc_scale:
        s = sum(enc_scale) / len(enc_scale)
        print("\nEncoders: the real distance was x{:.4f} what they reported (1.0 = right).".format(s))
        if abs(s - 1) > 0.02:
            print("    On the XRP that's ENCODER_PERCENT_OFFSET = {:.4f} (now 1/0.95 = 1.0526),".format(s / 0.95))
            print("    or keep that and set WHEEL_RADIUS = {:.5f} in laptop_fusion.py.".format(args.wheel_radius * s))
            print("    (Check on a measured straight too: slip in the circles also shows up here.)")
    if gyro and len(gyro) == 2 and abs(gyro[0] - gyro[1]) > 0.02:
        print("\n(The gyro scale differs between left and right by {:.3f}: the overshoot readings may be "
              "imprecise; repeat with more turns.)".format(abs(gyro[0] - gyro[1])))


def main():
    ap = argparse.ArgumentParser(description="Full-lock circle test: steering ratios, gyro scale, encoder check")
    ap.add_argument("--center", type=float, default=100.0, help="STEER_CENTER_DEG on the XRP (default %(default)s)")
    ap.add_argument("--range", type=float, default=60.0, help="STEER_RANGE_DEG on the XRP (default %(default)s)")
    ap.add_argument("--throttle", type=float, default=0.35, help="throttle while circling (default %(default)s)")
    ap.add_argument("--turns", type=int, default=3, help="full circles per side (default %(default)s)")
    ap.add_argument("--wheelbase", type=float, default=0.13643, help="m (default %(default)s)")
    ap.add_argument("--wheel-radius", type=float, default=0.0393, help="m, WHEEL_RADIUS (default %(default)s)")
    ap.add_argument("--track", type=float, default=0.11928, help="m between the rear wheels (default %(default)s)")
    ap.add_argument("--sides", default="left,right", help="which sides, in order (default %(default)s)")
    ap.add_argument("--timeout", type=float, default=60.0, help="give up after this many s per side")
    ap.add_argument("--xrp", help="the XRP's IP (default: found from its packets)")
    ap.add_argument("--out", default="full_lock_test.json", help="results file (default %(default)s)")
    args = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.bind(("0.0.0.0", SENSOR_PORT))
    except OSError:
        raise SystemExit("UDP {} is in use: close the game and laptop_fusion.py first".format(SENSOR_PORT))
    sock.settimeout(0.5)
    ip = args.xrp or find_xrp(sock)
    if ip is None:
        raise SystemExit("No packets from the XRP: is it on and on the same network?")
    print("XRP at {}".format(ip))

    kart = Kart(ip)

    def receiver():
        while kart.running:
            try:
                data, addr = sock.recvfrom(256)
            except socket.timeout:
                continue
            except OSError:
                break
            if addr[0] == ip:
                try:
                    kart.on_packet(data.decode().strip())
                except UnicodeDecodeError:
                    pass

    threading.Thread(target=receiver, daemon=True).start()
    send_thread = threading.Thread(target=kart.sender, daemon=True)
    send_thread.start()

    results = []
    try:
        time.sleep(0.5)
        for side in [s.strip() for s in args.sides.split(",") if s.strip()]:
            results.append(run_side(kart, side, args))
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        kart.set(0.0, 0.0)
        kart.running = False
        send_thread.join(timeout=1.0)
    if results:
        with open(args.out, "w") as f:
            json.dump({"settings": vars(args), "results": results}, f, indent=2)
        report(results, args)
        print("\n(saved to {})".format(args.out))


if __name__ == "__main__":
    main()
