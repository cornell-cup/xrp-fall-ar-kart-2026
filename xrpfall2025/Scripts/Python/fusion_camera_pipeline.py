"""RTSP capture, AprilTag detection and the camera's frame and pose buffers."""
from collections import deque
import math
import os
import socket
import struct
import threading
import time
from contextlib import contextmanager

import cv2
import numpy as np
from pupil_apriltags import Detector

import fusion_config as cfg
import fusion_core


@contextmanager
def suppress_stderr():
    devnull = os.open(os.devnull, os.O_WRONLY)
    orig = os.dup(2)
    try:
        os.dup2(devnull, 2); yield
    finally:
        os.dup2(orig, 2); os.close(orig); os.close(devnull)

def open_rtsp(url):
    cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG, [
        cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 10000,
        cv2.CAP_PROP_READ_TIMEOUT_MSEC, 10000,
        # One decoding thread: with several, FFmpeg holds frames back ~100-200 ms
        cv2.CAP_PROP_N_THREADS, 1,
    ])
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def find_pi():
    """Return the IP of the first candidate whose RTSP port answers."""
    # IPv4 only: on the hotspot, cornellcup2.local can resolve to an IPv6 address,
    # which FFmpeg can't use in an RTSP URL
    for host in cfg.PI_CANDIDATES:
        try:
            infos = socket.getaddrinfo(host, cfg.RTSP_PORT, socket.AF_INET, socket.SOCK_STREAM)
        except OSError:
            continue
        for info in infos:
            ip = info[4][0]
            try:
                with socket.create_connection((ip, cfg.RTSP_PORT), timeout=1.5):
                    pass
                print(f"[Camera] Pi found at {host} ({ip})")
                return ip
            except OSError:
                pass
    return None


def video_packet(frame, pose, packet):
    """Reuse one contiguous header + RGB buffer until the resolution changes."""
    h, w = frame.shape[:2]
    size = w * h * 3
    if len(packet) != 28 + size:
        packet = bytearray(28 + size)
    struct.pack_into("!III", packet, 0, w, h, size)
    struct.pack_into("<4f", packet, 12, pose is not None, *(pose or (0, 0, 0)))
    rgb = np.ndarray((h, w, 3), dtype=np.uint8, buffer=packet, offset=28)
    cv2.cvtColor(frame, cv2.COLOR_BGR2RGB, dst=rgb)
    return packet


class CameraPipeline:
    def __init__(self, tags, tap):
        self.tags = tags
        self.tap = tap
        self.running = True
        # quad_decimate 2.0 halves detection time. Use 1.0 if far tags are missed.
        self.detector = Detector(families="tag36h11", nthreads=4, quad_decimate=2.0)
        self.latest_frame = None
        self.latest_frame_id = 0
        # When latest_frame would have arrived without Wi-Fi delay (RemoteClock)
        self.latest_frame_time = 0.0
        self.frame_ready = threading.Condition()
        self.frames_to_show = deque()
        self.jitter = deque(maxlen=2 * cfg.VIDEO_MAX_FPS)
        self.hold = cfg.VIDEO_HOLD_S
        self.last_arrival = None
        self.late_since = None
        self.frame_late_ms = []
        self.received = 0
        self.gaps_ms = []
        self.queue_ms = []
        self.dropped = 0

        self.latest_robot_pose_world = None
        self.latest_robot_pose_lock = threading.Lock()
        # Tags visible in the last processed frame, for the AR overlay:
        # [{"id", "corners": [[x,y]*4], "center": [x,y], "name"}, ...]
        self.latest_visible_tags = []
        self.latest_visible_tags_lock = threading.Lock()
        self.latest_visible_tags_time = 0.0

    def set_tags(self, tags):
        with self.latest_robot_pose_lock:
            self.tags = tags
            self.latest_robot_pose_world = None

    def tag_pose(self):
        with self.latest_robot_pose_lock:
            return self.latest_robot_pose_world

    def overlay(self):
        with self.latest_visible_tags_lock:
            if time.time() - self.latest_visible_tags_time > cfg.TAG_FRESHNESS_S:
                return []
            return list(self.latest_visible_tags)

    def stop(self):
        with self.frame_ready:
            self.running = False
            self.frame_ready.notify_all()

    def reset_stream(self):
        with self.frame_ready:
            self.frames_to_show.clear()
            self.latest_frame = None
            self.last_arrival = None
            self.late_since = None
            self.jitter.clear()
            self.hold = cfg.VIDEO_HOLD_S
            self.frame_ready.notify_all()

    def publish(self, frame, frame_time, arrival, now):
        # Keep the wall-clock timestamp for fusion. Schedule playback on a monotonic clock.
        late = max(0.0, arrival - frame_time)
        with self.frame_ready:
            if self.last_arrival is not None:
                self.gaps_ms.append((now - self.last_arrival) * 1000)
            self.received += 1
            self.last_arrival = now
            self.frame_late_ms.append(late * 1000)
            self.jitter.append(late)
            if len(self.jitter) >= 20:
                # Ignore an isolated retransmission and its burst of catch-up frames.
                p90 = sorted(self.jitter)[math.ceil(len(self.jitter) * 0.90) - 1]
                target = min(cfg.VIDEO_MAX_HOLD_S, max(cfg.VIDEO_MIN_HOLD_S, p90 + 0.002))
                # Adjust gradually so a burst doesn't itself cause a visible pause.
                self.hold += min(0.002, max(-0.0005, target - self.hold))

            if len(self.frames_to_show) == 8:
                self.frames_to_show.popleft()
                self.dropped += 1
            due = now - late + self.hold
            # A persistent increase in network delay can make every frame overdue.
            # Resume live playback instead of going blank until RemoteClock catches up.
            if now - due <= 1 / cfg.VIDEO_MAX_FPS:
                self.late_since = None
            elif self.late_since is None:
                self.late_since = now
            elif now - self.late_since >= 0.1:
                due = now
            self.frames_to_show.append((due, now, frame, frame_time))
            self.latest_frame = frame
            self.latest_frame_id += 1
            self.latest_frame_time = frame_time
            self.frame_ready.notify_all()

    def _take_due(self, now):
        # Never replay a backlog after a TCP stall, even if only one old frame arrived.
        result = None
        while self.frames_to_show and self.frames_to_show[0][0] <= now:
            due, arrival, frame, stamp = self.frames_to_show.popleft()
            if now - due > 1 / cfg.VIDEO_MAX_FPS:
                self.dropped += 1
                continue
            if result is not None:
                self.dropped += 1
            result = frame, stamp, arrival
        return result

    def next_frame(self, earliest):
        with self.frame_ready:
            while self.running:
                if not self.frames_to_show:
                    self.frame_ready.wait()
                    continue
                now = time.monotonic()
                wait = max(earliest, self.frames_to_show[0][0]) - now
                if wait > 0:
                    self.frame_ready.wait(wait)
                    continue
                result = self._take_due(now)
                if result is not None:
                    frame, stamp, arrival = result
                    self.queue_ms.append((now - arrival) * 1000)
                    return frame, stamp
            return None, None

    def video_report(self, elapsed):
        with self.frame_ready:
            received, self.received = self.received, 0
            gaps, self.gaps_ms = self.gaps_ms, []
            waits, self.queue_ms = self.queue_ms, []
            dropped, self.dropped = self.dropped, 0
            hold = self.hold
            age = None if self.last_arrival is None else time.monotonic() - self.last_arrival
        last = f"{age * 1000:.0f}ms ago" if age is not None else "none"
        counts = "/".join(str(sum(g > threshold for g in gaps)) for threshold in (50, 100, 200))
        return (f"[Video] in {received / elapsed:.1f} fps, last {last}, "
                f"max gap {max(gaps, default=0):.0f}ms, gaps >50/100/200ms {counts}, "
                f"hold {hold * 1000:.1f}ms, queue avg {sum(waits) / max(1, len(waits)):.1f}ms, "
                f"skipped {dropped}")

    def grabber_thread(self):
        """On each (re)connect the first PI_CANDIDATES address that answers is
        used, so the camera is found on any of the networks"""
        while self.running:
            pi_ip = find_pi()
            if pi_ip is None:
                print(f"[Camera] Pi not reachable at any of {cfg.PI_CANDIDATES}, retrying in 3s...")
                time.sleep(3); continue
            rtsp_url = f"rtsp://{pi_ip}:{cfg.RTSP_PORT}/cam"
            print(f"[Camera] Connecting to {rtsp_url}")
            cap = open_rtsp(rtsp_url)
            if not cap.isOpened():
                print("[Camera] Failed to open, retrying in 3s...")
                cap.release(); time.sleep(3); continue
            print("[Camera] RTSP connected")
            self.reset_stream()
            frame_clock = fusion_core.RemoteClock()
            last_stamp = None
            fail = 0
            while self.running:
                ret, frame = cap.read()
                if not ret:
                    fail += 1
                    if fail > 10:
                        print("[Camera] Lost connection, reconnecting...")
                        break
                    time.sleep(0.05); continue
                fail = 0
                now = time.monotonic()
                arrival = frame_time = time.time()
                # the camera's own timestamp for this frame
                stamp = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
                if math.isfinite(stamp) and (last_stamp is None or stamp > last_stamp):
                    frame_time = frame_clock.time(frame_time, stamp)
                last_stamp = stamp
                self.publish(frame, frame_time, arrival, now)
            cap.release()
            if self.running: time.sleep(2)


# Detection thread
    def detector_thread(self):

        last_processed_id = -1
        fps_n = 0
        fps_t = time.time()

        while self.running:
            with self.frame_ready:
                self.frame_ready.wait_for(lambda: not self.running or (
                    self.latest_frame is not None and self.latest_frame_id != last_processed_id))
                if not self.running:
                    return
                frame = self.latest_frame
                frame_time = self.latest_frame_time
                last_processed_id = self.latest_frame_id

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            with suppress_stderr():
                results = self.detector.detect(
                    gray, estimate_tag_pose=True,
                    camera_params=cfg.Camera_params, tag_size=cfg.TAG_SIZE,
                )

            valid = [t for t in results if 0 <= t.tag_id <= cfg.MAX_TAG_ID]

            # every tag in view, as the detector saw it (tag pose in the camera frame),
            # for Scripts/Python/Tools/slam_record.py to build the tag map from
            if valid:
                self.tap("detections", time.time(), frame_time=frame_time, tags=[
                    {"id": int(t.tag_id), "R": np.asarray(t.pose_R).tolist(),
                     "t": [float(v) for v in np.asarray(t.pose_t).ravel()],
                     "margin": float(t.decision_margin), "err": float(t.pose_err)}
                    for t in valid])

            # Overlay info: each tag's corners
            overlay_tags = []
            for tag in valid:
                corners = tag.corners.tolist()      # [[x,y]*4]
                center = tag.center.tolist()        # [x,y]
                overlay_tags.append({
                    "id": int(tag.tag_id),
                    "name": cfg.TAG_LABELS.get(int(tag.tag_id), f"TAG {int(tag.tag_id)}"),
                    "corners": corners,
                    "center": center,
                })

            with self.latest_visible_tags_lock:
                self.latest_visible_tags = overlay_tags
                self.latest_visible_tags_time = time.time()

            # Localization update from closest tag
            if valid:
                tag = min(valid, key=lambda t: abs(t.pose_t[2][0]))
                tags_used = self.tags
                trans_G_A = tags_used.get(tag.tag_id)
                if trans_G_A is not None:
                    trans_C_A = np.identity(4)
                    trans_C_A[:3, :3] = tag.pose_R
                    trans_C_A[:3, 3] = tag.pose_t[:, 0]
                    try:
                        trans_A_C = np.linalg.inv(trans_C_A)
                        trans_R_G = trans_G_A @ trans_A_C @ cfg.trans_R_C
                        r_x = float(trans_R_G[0, 3])
                        r_y = float(trans_R_G[1, 3])
                        r_theta = math.atan2(trans_R_G[1, 0], trans_R_G[0, 0])
                        # Where the tag is relative to the robot (reliable, unlike the tag's angle)
                        rel = cfg.trans_C_R @ trans_C_A[:, 3]
                        new_pose = {
                            "x": r_x, "y": r_y, "theta": r_theta,
                            "tag_id": int(tag.tag_id), "time": frame_time,
                            "tag_x": float(trans_G_A[0, 3]), "tag_y": float(trans_G_A[1, 3]),
                            "rel_x": float(rel[0]), "rel_y": float(rel[1]),
                        }
                        with self.latest_robot_pose_lock:
                            # skip if the tags changed meanwhile
                            if tags_used is self.tags:
                                self.latest_robot_pose_world = new_pose
                        self.tap("tag", time.time(), pose=new_pose)
                    except np.linalg.LinAlgError:
                        pass

            fps_n += 1
            now = time.time()
            if now - fps_t >= cfg.PRINT_EVERY_S:
                fps_n = int(fps_n / (now - fps_t))
                tag_str = "no tag"
                last_pose = self.latest_robot_pose_world
                if last_pose:
                    age = now - last_pose["time"]
                    tag_str = f"tag {last_pose['tag_id']} ({'fresh' if age < cfg.TAG_FRESHNESS_S else f'STALE {age:.1f}s'})"
                print(f"[Detect] {fps_n} fps | {tag_str}")
                fps_n = 0; fps_t = now
