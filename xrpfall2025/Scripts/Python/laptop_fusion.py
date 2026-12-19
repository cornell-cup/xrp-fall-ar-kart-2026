"""
laptop_fusion.py

Single laptop-side fusion + routing node. Combines:

    1. RTSP video grab from the Pi (background thread)
    2. AprilTag detection + camera->world transform (background thread)
    3. Ackermann EKF from the XRP's sensors (sensor thread): each encoder
       packet runs predict + encoder correction, each IMU packet predict + IMU
       correction; tag poses are worked in gradually
    4. Forwards fused state to Godot (UDP 6000, JSON {x, y, angle}), only
       while the XRP is being heard
    5. Streams RGB video frames to Godot (TCP 6001), each with the kart's
       pose when it was taken
    6. Forwards Godot gamepad packets to the XRP (UDP 4003 -> XRP:4002)
    7. Forwards AprilTag detections to Godot (UDP 6002, JSON ar_tags, ~30 Hz)
       for the labels above each detected tag in AR mode
    8. Takes Track Builder commands from Godot (UDP 6007, JSON {cmd, seq},
       acked back) and builds the track's tag map (control thread)

Architecture:
    XRP   --ENC / IMU packets--UDP:5005---------> us  (see xrp_raw_sensors.py)
    Pi    --RTSP (TCP)-------TCP:8554---------> us
    us    --{x,y,angle} JSON--UDP:6000--------> Godot (kart pose)
    us    --RGB frames + pose-TCP:6001--------> Godot (video backdrop)
    us    --ar_tags JSON-----UDP:6002---------> Godot (AR overlays)
    Godot --{cmd,seq} JSON---UDP:6007---------> us  (Track Builder; acked back)
    us    --pose + covariance-UDP:6005--------> pose_overlay.py (optional)
    us    --raw packets, tags-UDP:6006--------> Scripts/Python/Tools/slam_record.py / twin_record.py (optional)
    Godot --gamepad bytes----UDP:4003---------> us --UDP:4002--> XRP
    (XRP --"ACK,<seq>"--UDP:6003--> Godot directly, for latency; not through us)
"""
# IMPORTANT: env vars must be set BEFORE `import cv2`

import os, sys, tempfile, traceback, threading

def _open_log():
    if getattr(sys, "frozen", False):
        here = tempfile.gettempdir() if sys.platform == "darwin" else os.path.dirname(sys.executable)
    else:
        here = os.path.dirname(os.path.abspath(__file__))

    for d in (here, os.path.expanduser("~"), tempfile.gettempdir()):
        try:
            p = os.path.join(d, "laptop_fusion.log")
            return open(p, "w", buffering=1), p
        except OSError:
            continue
    return None, None

def _output_is_piped():
    """True when launched by the game, which reads our output through a pipe."""
    import stat
    try:
        return stat.S_ISFIFO(os.fstat(1).st_mode)
    except OSError:
        return False

if _output_is_piped():
    # Flush every printed line, so the game's fusion.log fills in as fusion runs
    sys.stdout.reconfigure(line_buffering=True)
    _log_f, _log_path = None, None
else:
    _log_f, _log_path = _open_log()
if _log_f:
    try:
        os.dup2(_log_f.fileno(), 1)
        os.dup2(_log_f.fileno(), 2)
    except OSError:
        pass
    sys.stdout = _log_f
    sys.stderr = _log_f
    print(f"[BOOT] python={sys.executable} cwd={os.getcwd()} "
          f"argv={sys.argv} log={_log_path}", flush=True)

    def _thread_excepthook(args):
        print(f"[THREAD CRASH] {args.thread.name}", file=_log_f)
        traceback.print_exception(args.exc_type, args.exc_value,
                                  args.exc_traceback, file=_log_f)
        _log_f.flush()
    threading.excepthook = _thread_excepthook

# How the video comes from the Pi. "udp": a lost packet smears part of a frame.
# "tcp": nothing is lost, but a lost packet stalls the video until it's resent.
# Use "tcp" if the picture smears or there's no video (e.g. UDP blocked)
RTSP_TRANSPORT = "tcp"
os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = (
    f"rtsp_transport;{RTSP_TRANSPORT}"
    "|fflags;nobuffer"
    "|flags;low_delay"
    "|reorder_queue_size;0"
    "|max_delay;0"
    # UDP receive buffer: room for a whole keyframe, which arrives as a burst
    "|buffer_size;1048576"
)
os.environ["OPENCV_LOG_LEVEL"] = "ERROR"
os.environ["AV_LOG_FORCE_NOCOLOR"] = "1"

import ctypes
import time
import math
import json
import socket
from fusion_drive_guard import DriveGuard

import numpy as np

# fusion_core.py and its helpers are found next to this file (or in its Scripts
# folder), so this runs from any working directory
_here = os.path.dirname(os.path.abspath(sys.executable if getattr(sys, "frozen", False) else __file__))
for _d in (_here, os.path.join(_here, "Scripts")):
    if os.path.exists(os.path.join(_d, "fusion_core.py")) and _d not in sys.path:
        sys.path.insert(0, _d)
import fusion_core
import fusion_tag_map as tag_map
import fusion_track_mapper as track_mapper

import fusion_config as cfg
from fusion_camera_pipeline import CameraPipeline, video_packet

reset_pose = False

# Latest fused state and sensor values, for the status lines
x = 0
y = 0
theta = np.pi/2
enc_l = 0
enc_r = 0
heading = 0
speed = 0.0
# Raw IMU turning since start (rad, for GYRO_SCALE) and encoder distance (m, rear
# wheel average). At full lock, distance / turning = the turning radius
total_turned_raw = 0.0
total_driven_m = 0.0

def control_thread():
    global reset_pose
    json_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    json_sock.bind((cfg.GODOT_HOST, cfg.GODOT_JSON_PORT))
    json_sock.settimeout(0.5)
    last_done = None   # (sender, seq) of the last command done
    ok = True          # whether that command worked
    building = None    # (sender, seq) of the build_map command being worked on, and its thread
    build_thread = None

    while running:
        try:
            data, addr = json_sock.recvfrom(4096)
        except socket.timeout:
            continue
        try:
            msg = json.loads(data)
            seq = msg["seq"]
            cmd = msg["cmd"]
        except (ValueError, KeyError, TypeError):
            json_sock.sendto(json.dumps({"ok": False}).encode(), addr)
            continue

        # Commands from Godot: {"cmd", "seq"}, acked with the same seq.
        # start: reset to (0, 0) facing forward. tag_map: a JSON path, "default" (the
        #   launch tags) or null (no tags)
        # located: ok once tags have placed the kart since the start (no reset needed)
        # record (dir), lap_start, lap_end, build_map: the Track Builder's tag map
        #   (fusion_track_mapper.py)

        if last_done == (addr, seq):
            pass   # a resend of a command already done only needs its ack again
        elif cmd == "start":
            tag_map_path = msg.get("tag_map")
            ok = True
            if tag_map_path == "default":
                new_tags = DEFAULT_TAG_WORLD
            elif tag_map_path is None:
                new_tags = {}
            else:
                try:
                    new_tags = tag_map.load(tag_map_path)[0]
                except (OSError, ValueError, KeyError, TypeError, AttributeError) as e:
                    print(f"[Tags] Couldn't read {tag_map_path} ({e}); driving without tags")
                    new_tags, ok = {}, False
            # with the last tag pose cleared, as it was worked out from the old tags
            camera.set_tags(new_tags)
            print(f"[Tags] Start: tag map {tag_map_path}, using tags {sorted(new_tags)}")
            reset_pose = True
            while reset_pose and running:
                time.sleep(0.005)
        elif cmd == "located":
            with latest_fused_lock:
                ok = tags_agreeing >= 5 and time.time() - last_tag_used < 1.0
                print(f"[Tags] Go: {'the tags have placed the kart' if ok else 'not placed by a tag, starting from (0, 0)'} "
                      f"(last {tags_agreeing} readings agree)")
        elif cmd == "record":
            try:
                mapper.start(msg["dir"], cfg.camera_mounting(), cfg.fusion_config())
                ok = True
            except (OSError, KeyError, TypeError) as e:
                print(f"[Map] Couldn't start recording: {e}")
                ok = False
        elif cmd == "lap_start":
            mapper.lap_start()
            ok = True
        elif cmd == "lap_end":
            mapper.lap_end()
            ok = True
        elif cmd == "build_map":
            # takes a few seconds, so it runs in its own thread; the game resends until done
            if building != (addr, seq):
                building = (addr, seq)
                build_thread = threading.Thread(target=mapper.build, daemon=True)
                build_thread.start()
            if build_thread.is_alive():
                json_sock.sendto(json.dumps({"busy": seq}).encode(), addr)
                continue
            ok = mapper.ok
        else:
            ok = False
        last_done = (addr, seq)

        json_sock.sendto(json.dumps({"ack": seq, "ok": ok}).encode(), addr)


# Saved once as a file, to compare with a SLAM map:
# python Scripts/Python/fusion_slam_build_map.py ... --compare tag_map_hand.json
_hand_path = os.path.join(_here, "tag_map_hand.json")
if not getattr(sys, "frozen", False) and not os.path.exists(_hand_path):
    try:
        tag_map.save(_hand_path, {k: {"T": v, "size_m": cfg.TAG_SIZE} for k, v in cfg.HAND_TAG_WORLD.items()},
                     source="hand-measured (fusion_config.py HAND_TAG_WORLD)")
    except OSError:
        pass

# The map file's tags, else the hand-measured ones
DEFAULT_TAG_WORLD = tag_map.load_tag_world(cfg.TAG_MAP_FILE, fallback=cfg.HAND_TAG_WORLD, tag_size=cfg.TAG_SIZE)
_twin_tap_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)


# Records the Track Builder's laps and builds their tag maps
mapper = track_mapper.TrackMapper()


def twin_tap(kind, t, **data):
    """Sends one event to TWIN_TAP_PORT for Scripts/Python/Tools/twin_record.py, and to the
    Track Builder's recording if there's one going."""
    data["kind"], data["t"] = kind, t
    try:
        mapper.tap(data)
    except (OSError, TypeError, ValueError) as e:
        print(f"[Map] Recording error: {e}")
    if not cfg.TWIN_TAP:
        return
    try:
        _twin_tap_sock.sendto(json.dumps(data).encode(), ("127.0.0.1", cfg.TWIN_TAP_PORT))
    except (OSError, TypeError, ValueError):
        pass   # nothing listening is fine


camera = CameraPipeline(DEFAULT_TAG_WORLD, twin_tap)

latest_fused = None  # {"x", "y", "theta", "v", "cov"} (cov: 3x3 of x, y, theta)
latest_fused_lock = threading.Lock()
# The last second of poses, [(time, x, y, theta), ...], for frame_pose()
latest_poses = []
# When the filter last used a tag, and how many readings in a row agreed with it
last_tag_used = 0.0
tags_agreeing = 0
xrp_late_ms = []   # how late each XRP packet arrived, for the [Timing] line
# NIS of each correction since the last debug packet: kind -> [dof, [values]]
# (guarded by latest_fused_lock)
nis_pending = {}

# The newest tag pose, from the detector thread, as last read by the sensor thread
pose_w = None

drive_guard = DriveGuard()  # guarded by latest_fused_lock

running = True

def high_priority():
    """Puts the calling thread at macOS's highest ordinary priority (what it gives
    the app in use). Without it, when the laptop is busy (the game, the editor),
    the threads here were sometimes left waiting for up to a second, which showed
    as lag spikes in the kart's position and controls."""
    if sys.platform != "darwin":
        return
    try:
        # 0x21 = QOS_CLASS_USER_INTERACTIVE
        ctypes.CDLL(None).pthread_set_qos_class_self_np(0x21, 0)
    except (OSError, AttributeError) as e:
        print(f"[Priority] Couldn't raise a thread's priority: {e}")


def start_thread(target, name=None):
    """A daemon thread at high priority."""
    def run():
        high_priority()
        target()
    thread = threading.Thread(target=run, daemon=True, name=name or target.__name__)
    thread.start()
    return thread


# AR tag broadcaster: sends overlay info to Godot at ~30 Hz
def ar_tags_thread():
    """Push the latest detected tag list to Godot for AR overlays.
    Runs at ~30 Hz so labels track the tag smoothly even between detections.
    Sends an empty 'tags' array when nothing is visible so Godot can
    hide stale labels."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target = (cfg.GODOT_HOST, cfg.GODOT_AR_TAGS_PORT)
    interval = 1.0 / 30.0
    print(f"[AR] Broadcasting tag overlays to {target}")

    while running:
        tags = camera.overlay()

        try:
            payload = json.dumps({
                "type": "ar_tags",
                "tags": tags,
                "frame_w": cfg.FRAME_W_DEFAULT,
                "frame_h": cfg.FRAME_H_DEFAULT,
                "timestamp": time.time(),
            })
            sock.sendto(payload.encode(), target)
        except Exception as e:
            print("[AR] send error:", e)

        time.sleep(interval)


# Sensor loop + EKF (own thread)
def sensor_ekf_thread():
    """Receives the XRP's packets and runs each through the fusion
    (fusion_core.FusionCore: which XRP to follow, the EKF's predict and
    corrections, the tag poses), then publishes the result."""
    global latest_fused, latest_poses, last_tag_used, tags_agreeing, x, y, theta, speed, enc_l, enc_r, heading
    global pose_w, total_turned_raw, total_driven_m, reset_pose
    print("[DEBUG] Entered sensor_ekf_thread()", flush=True)

    sensor_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sensor_sock.bind(("0.0.0.0", cfg.SENSOR_PORT))
    sensor_sock.settimeout(0.5)
    print(f"[Sensor] Listening for XRP encoder and IMU packets on UDP {cfg.SENSOR_PORT}")

    core = fusion_core.FusionCore(cfg.fusion_config())
    last_config_tap = 0.0

    while running:
        if reset_pose:
            core.ekf = None
            # nothing is sent to the game until the next packet's fresh pose
            with latest_fused_lock:
                drive_guard.reset()
                latest_fused = None
                latest_poses = []
                tags_agreeing = 0
            reset_pose = False
        try:
            data, addr = sensor_sock.recvfrom(256)
        except socket.timeout:
            continue
        received = time.monotonic()
        now = time.time()

        try:
            text = data.decode("utf-8").strip()
        except UnicodeDecodeError:
            continue

        tag_pose = camera.tag_pose()

        # for Scripts/Python/Tools/twin_record.py: the packet, its arrival time and tag pose
        # (and the settings every 2 s)
        if now - last_config_tap >= 2.0:
            twin_tap("config", now, config=core.cfg)
            twin_tap("camera", now, **cfg.camera_mounting())
            last_config_tap = now
        twin_tap("sensor", now, text=text, ip=addr[0],
                 tag_time=None if tag_pose is None else tag_pose["time"])

        kind = core.process(text, addr[0], now, tag_pose)
        if kind is None:
            continue

        x, y, theta, speed = core.x, core.y, core.theta, core.speed
        enc_l, enc_r, heading = core.enc_l, core.enc_r, core.heading
        total_turned_raw, total_driven_m = core.total_turned_raw, core.total_driven_m
        pose_w = core.pose_w
        fused = core.fused()
        poses = core.recent_poses()
        nis = core.take_nis()
        with latest_fused_lock:
            drive_guard.record(core.xrp_ip, kind, received)
            latest_fused = fused
            latest_poses = poses
            tags_agreeing = core.tags_agreeing
            if core.camera_used:
                last_tag_used = now
            xrp_late_ms.append(core.xrp_clock.late * 1000)
            for k, value, dof in nis:
                entry = nis_pending.setdefault(k, [dof, []])
                entry[0] = dof
                entry[1].append(value)
        twin_tap("fused", now, x=x, y=y, theta=theta, v=speed, cov=fused["cov"], nis=nis)

    sensor_sock.close()


# Video forwarder to Godot (raw RGB over TCP)
convert_ms = []
send_ms = []


def take_late(values):
    """Median, 95th percentile and worst of these ms values, then clears them."""
    v = sorted(values[:])
    del values[:len(v)]
    return f"{v[len(v) // 2]:.0f} ms, 1 in 20 over {v[int(len(v) * 0.95)]:.0f}, worst {v[-1]:.0f}" if v else "none"


def game_pose(x, y, theta):
    """A fused pose in the game's terms: cm ahead of the start, cm to its left, heading in degrees."""
    return y * 100, -(x * 100), math.degrees(theta)


def frame_pose(frame_time):
    """game_pose() of the kart when a frame was taken (frame_time: its arrival time,
    see latest_frame_time), or None if the XRP isn't being heard."""
    with latest_fused_lock:
        poses = latest_poses
    taken = frame_time - cfg.CAMERA_LATENCY_S
    if not poses or taken > poses[-1][0] + 0.3:
        return None
    # (just after a reset, frames are older than any pose: use the first one)
    i = next((j for j, p in enumerate(poses) if p[0] >= taken), len(poses) - 1)
    after, before = poses[i], poses[max(i - 1, 0)]
    k = 0.0
    if after[0] > before[0]:
        k = min(max((taken - before[0]) / (after[0] - before[0]), 0.0), 1.0)
    turn = (after[3] - before[3] + math.pi) % (2 * math.pi) - math.pi
    return game_pose(before[1] + k * (after[1] - before[1]), before[2] + k * (after[2] - before[2]),
                     before[3] + k * turn)


def godot_video_server_thread():
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("0.0.0.0", cfg.GODOT_VIDEO_PORT))
    server.listen(5)
    server.settimeout(0.5)
    print(f"[Video] TCP server on {cfg.GODOT_VIDEO_PORT}, waiting for Godot...")

    packet = bytearray()
    min_interval = 0.8 / cfg.VIDEO_MAX_FPS
    while running:
        try:
            conn, addr = server.accept()
        except socket.timeout:
            continue
        with conn:
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            print(f"[Video] Godot connected from {addr}")
            earliest = 0.0
            while running:
                frame, frame_time = camera.next_frame(earliest)
                if frame is None:
                    break
                start = time.monotonic()
                earliest = start + min_interval
                packet = video_packet(frame, frame_pose(frame_time), packet)
                converted = time.monotonic()
                try:
                    conn.sendall(packet)
                except OSError:
                    print("[Video] Godot disconnected")
                    break
                convert_ms.append((converted - start) * 1000)
                send_ms.append((time.monotonic() - converted) * 1000)


# Gamepad relay
def gamepad_relay_thread():
    relay_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    relay_sock.bind(("127.0.0.1", cfg.GAMEPAD_RELAY_PORT))
    relay_sock.settimeout(0.5)

    forward_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        forward_sock.setsockopt(socket.IPPROTO_IP, socket.IP_TOS, cfg.CONTROL_PACKET_TOS)
        print("[Gamepad] Control packets marked high priority")
    except (OSError, AttributeError) as e:
        print(f"[Gamepad] Could not mark control packets high priority ({e}), sending normally")
    print(f"[Gamepad] Relay listening on 127.0.0.1:{cfg.GAMEPAD_RELAY_PORT}, "
          f"forwarding to XRP:{cfg.XRP_GAMEPAD_PORT}")

    pkt_count = 0
    last_print = time.time()
    last_warn_no_xrp = 0

    while running:
        try:
            data, _ = relay_sock.recvfrom(256)
        except socket.timeout:
            continue

        with latest_fused_lock:
            target_ip = drive_guard.ip
            data = drive_guard.packet(data, time.monotonic())
        if data is None:
            continue

        if target_ip is None:
            now = time.time()
            if now - last_warn_no_xrp > 5.0:
                print("[Gamepad] Got packet from Godot but XRP IP unknown yet")
                last_warn_no_xrp = now
            continue

        try:
            forward_sock.sendto(data, (target_ip, cfg.XRP_GAMEPAD_PORT))
            pkt_count += 1
        except OSError as e:
            print(f"[Gamepad] Forward error: {e}")

        now = time.time()
        if now - last_print >= 5.0:
            print(f"[Gamepad] Forwarded {pkt_count} packets to {target_ip} in last 5s")
            pkt_count = 0
            last_print = now


# Main: starts the threads, then sends the fused pose to Godot
def send_debug_pose(sock, fused):
    """The estimate in the map frame (metres, radians) with its covariance, the
    latest tag-only pose if it's fresh, and the NIS of the corrections since the
    last packet, to DEBUG_POSE_PORT for pose_overlay.py."""
    global nis_pending
    msg = {"x": fused["x"], "y": fused["y"], "theta": fused["theta"],
           "v": fused["v"], "cov": fused["cov"], "time": time.time()}
    # the corrections' NIS since the last packet: {kind: {"dof", "values"}}
    with latest_fused_lock:
        pending, nis_pending = nis_pending, {}
    if pending:
        msg["nis"] = {k: {"dof": d, "values": v} for k, (d, v) in pending.items()}
    tag = camera.tag_pose()
    if tag is not None and time.time() - tag["time"] < cfg.TAG_FRESHNESS_S:
        msg["tag"] = {"x": tag["x"], "y": tag["y"], "theta": tag["theta"], "id": int(tag["tag_id"])}
    try:
        sock.sendto(json.dumps(msg).encode(), (cfg.DEBUG_POSE_HOST, cfg.DEBUG_POSE_PORT))
    except OSError:
        pass   # nothing listening is fine


def main():
    global running

    high_priority()   # this thread sends the poses to the game
    pose_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    print(f"[Pose] Will send fused state to {cfg.GODOT_HOST}:{cfg.GODOT_POSE_PORT}")

    start_thread(camera.grabber_thread)
    start_thread(camera.detector_thread)
    start_thread(godot_video_server_thread)
    start_thread(gamepad_relay_thread)
    start_thread(ar_tags_thread)
    start_thread(control_thread)

    print("[DEBUG] Starting sensor thread", flush=True)
    sensor_thread = start_thread(sensor_ekf_thread, name="SensorEKF")
    print("[DEBUG] Sensor thread started:", sensor_thread.is_alive(), flush=True)

    sent_count = 0
    last_print = time.time()

    try:
        while running:
            try:
                # Only once an XRP is heard and the filter has a state, so the game doesn't
                # treat the default pose as a live robot
                with latest_fused_lock:
                    fused = latest_fused if drive_guard.fresh(time.monotonic()) else None
                if fused is not None:
                    ahead, left, angle = game_pose(fused["x"], fused["y"], fused["theta"])
                    payload = json.dumps({"x": ahead, "y": left, "angle": angle})
                    pose_sock.sendto(payload.encode(), (cfg.GODOT_HOST, cfg.GODOT_POSE_PORT))
                    send_debug_pose(pose_sock, fused)
                    sent_count += 1
            except Exception as e:
                print("[Pose] send error:", e)

            now = time.time()
            if now - last_print >= cfg.PRINT_EVERY_S:
                pw = pose_w
                if pw is None:
                    tag_info = "no tag yet"
                else:
                    age = now - pw["time"]
                    if age < cfg.TAG_FRESHNESS_S:
                        tag_info = f"tag fresh ({age*1000:.0f}ms old)"
                    else:
                        tag_info = f"tag STALE ({age:.1f}s old)"
                rate = sent_count / (now - last_print)
                print(f"[Sensor] enc_l={enc_l:+.3f} enc_r={enc_r:+.3f} rev | "
                      f"heading={math.degrees(heading):+.1f}° | since start: turned "
                      f"{math.degrees(total_turned_raw):+.1f}° (IMU, raw), drove {total_driven_m:.3f} m "
                      f"(encoders) | {rate:.0f} poses/s to game")
                print(f"[EKF]    fused x={x:.2f} y={y:.2f} m "
                      f"th={math.degrees(theta):+.0f}° v={speed:+.2f} m/s | {tag_info}")
                print(f"[Timing] late by: XRP packets {take_late(xrp_late_ms)}, video frames {take_late(camera.frame_late_ms)}")
                print(camera.video_report(now - last_print),
                      f"| pack {take_late(convert_ms)} | send {take_late(send_ms)}")
                sent_count = 0
                last_print = now

            time.sleep(1.0 / cfg.POSE_SEND_HZ)

    except KeyboardInterrupt:
        print("\n[Main] Interrupted, shutting down...")
    except Exception:
        traceback.print_exc()
    finally:
        running = False
        camera.stop()
        time.sleep(0.3)


if __name__ == "__main__":
    main()
