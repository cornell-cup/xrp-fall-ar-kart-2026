"""Live kart calibration and network settings shared by fusion and the camera."""
import math
import os
import sys

import numpy as np
import fusion_core

# Where to look for the Pi's camera; the first to answer on the RTSP port wins,
# so this works on the Pi's hotspot or CornellCup-Web. An address on the command
# line (Godot's PI_IP) is tried first
PI_CANDIDATES = [a for a in sys.argv[1:2] if a] or [
    "192.168.0.138"
]

RTSP_PORT = 8554

SENSOR_PORT = 5005

GODOT_HOST = "127.0.0.1"
GODOT_POSE_PORT = 6000
GODOT_VIDEO_PORT = 6001

GODOT_AR_TAGS_PORT = 6002    # visible tags for the AR overlay

# The estimate, its uncertainty and the latest tag pose, as JSON, for
# Scripts/Python/Tools/pose_overlay.py. Sent with every pose; nothing needs to be listening
DEBUG_POSE_HOST = "127.0.0.1"
DEBUG_POSE_PORT = 6005
# Every XRP packet, tag pose, estimate and the settings, as JSON with arrival
# times, for Scripts/Python/Tools/twin_record.py to record and Scripts/Python/Tools/twin_replay.py to
# re-run. Nothing needs to be listening
TWIN_TAP = True
TWIN_TAP_PORT = 6006

GODOT_JSON_PORT = 6007

GAMEPAD_RELAY_PORT = 4003
XRP_GAMEPAD_PORT = 4002

# Fusion locks onto the first XRP it hears and ignores others until that one has
# been silent this long. Gamepad packets go to the locked XRP
XRP_LEASE_S = 3.0

# DSCP "expedited forwarding": Wi-Fi sends gamepad packets ahead of the video
CONTROL_PACKET_TOS = 0xB8

# How often the fused pose is sent to the game
POSE_SEND_HZ = 100

# False = encoders and IMU only (tags still detected), for debugging
APPLY_CAMERA_CORRECTION = True

TAG_FRESHNESS_S = 0.3

# Seconds between status lines
PRINT_EVERY_S = 2.0

VIDEO_MAX_FPS = 30
# Playout delay relative to the stream clock, separate from camera calibration.
VIDEO_MIN_HOLD_S = 0.010
VIDEO_MAX_HOLD_S = 0.040
VIDEO_HOLD_S = 0.020  # initial delay on connection

# Camera intrinsics fx, fy, cx, cy (wide mode)
Camera_params = [550.211, 548.004, 635.814, 359.188]
# Side of the tags' black square, in metres
TAG_SIZE = 0.08576
# Tags with higher IDs are ignored as stray detections
MAX_TAG_ID = 31
# Tag positions from Scripts/Python/fusion_slam_build_map.py; if missing, HAND_TAG_WORLD is used
# PyInstaller places data beside the bundled script under _internal.
TAG_MAP_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "tag_map.json")

# Tag names for the AR overlay (others show as "TAG n")
TAG_LABELS = {
    0: "TAG 0",
    1: "TAG 1",
    2: "TAG 2",
    3: "TAG 3",
    4: "TAG 4",
    5: "TAG 5",
    6: "TAG 6",
    7: "TAG 7",
}

# Capture size sent with the tag corners, so Godot can map pixels to the video
FRAME_W_DEFAULT = 1280
FRAME_H_DEFAULT = 720

# Camera mount on the kart (2° tilt, offsets in metres)

_theta_mount = np.radians(2)
s_theta = np.sin(_theta_mount); c_theta = np.cos(_theta_mount)
h1, l1, d = 0.03047, 0.007625, 0.02792
trans_R_C = np.array([
    [0,        1,         0,        0                          ],
    [s_theta,  0,         c_theta,  h1*c_theta + l1*s_theta    ],
    [c_theta,  0,        -s_theta, -d - h1*s_theta + l1*c_theta],
    [0,        0,         0,        1                          ],
])

# camera -> robot frame
trans_C_R = np.linalg.inv(trans_R_C)


# Hand measurements for the fallback map. Each row gives the gate endpoints,
# gate height, and the tag's vertical and depth offsets from its centre (metres).
_GATES = {
    0: (1.4144, -0.4572, 0.5856, -0.4572, 0.352425, -0.0058039, 0.010414),
    1: (0.2708, 1.8247, 1.685, 0.4105, 0.1169, 0, 0.01102),
    2: (0.7264, -1.7566, -0.7454, -0.4024, 0.11324, 0, 0.01013),
    3: (-0.9991, 0.4546, 0.9991, 0.3709, 0.352425, 0, 0.0099568),
    4: (0.15875, 1.13665, 0.43815, 1.22555, 0.10951, 0, 0),
    5: (0.8763, -1.1684, 0.5588, -1.2573, 0.10973, 0, 0),
}


def _gate_transform(x1, y1, x2, y2, height, vertical, depth):
    beta = np.arctan2(y1 - y2, x2 - x1)
    c, s = np.cos(beta), np.sin(beta)
    return np.array([
        [ c,  0, s, (x1 + x2) / 2 - s * depth],
        [-s,  0, c, (y1 + y2) / 2 - c * depth],
        [ 0, -1, 0, height + vertical],
        [ 0,  0, 0, 1],
    ])


HAND_TAG_WORLD = {key: _gate_transform(*row) for key, row in _GATES.items()}

# EKF
# metres. Set from three tag-mapped laps, which were 6% longer than 0.037 gave
WHEEL_RADIUS = 0.0393
CAR_WIDTH  = 0.11928   # meters between the two driven wheels (measured)
# Distance between the front and rear axles, in metres (the EKF's L, measured)
WHEELBASE = 0.13643
# The filter tracks the middle of the rear axle (the point the motion model is
# exact for). Tags locate a point this far ahead of it, so each tag reading is
# moved back first; otherwise the estimate swung outward in turns
TAG_POINT_AHEAD_OF_REAR_AXLE_M = 0.03513
# The point sent to the game, this far ahead of the rear axle (WHEELBASE / 2 =
# the kart's middle)
OUTPUT_POINT_AHEAD_OF_REAR_AXLE_M = TAG_POINT_AHEAD_OF_REAR_AXLE_M
# Steering ratio from the full-lock turning circle (rear axle middle): wheel angle
# atan(WHEELBASE / radius) over the servo angle (0.75 m -> 20° of wheel for 40° of
# servo). Must match the same constants in xrp_raw_sensors.py
FULL_LOCK_TURN_DIAMETER_M = 0.75
FULL_LOCK_SERVO_DEG = 40.0
STEER_RATIO = math.degrees(math.atan(WHEELBASE / (FULL_LOCK_TURN_DIAMETER_M / 2))) / FULL_LOCK_SERVO_DEG
# Per-direction ratios, if the kart turns tighter one way. Measure like STEER_RATIO
# or fit in Scripts/Python/Tools/twin_replay.py (--fit STEER_RATIO_LEFT,STEER_RATIO_RIGHT)
STEER_RATIO_LEFT = STEER_RATIO
STEER_RATIO_RIGHT = 0.5176
# +1: servo below 90° turns the kart right (clockwise). Flip if the fused heading
# turns opposite to the kart
STEER_SIGN = 1.0
# Servo angle that actually drives straight (linkage trim). Fit in
# Scripts/Python/Tools/twin_replay.py (--fit SERVO_CENTER_DEG) or find by trial
SERVO_CENTER_DEG = 100.0
# Rear-wheel slip in turns, 0..1 (encoders over-reading). ~0 with the XRP's
# differential; if --fit TURN_SLIP finds more, check the XRP's steering settings
TURN_SLIP = 0.0
# The XRP's electronic differential (must match xrp_raw_sensors.py). The model uses
# it for the outer wheel's speed limit in sharp turns. 0 = none
DIFF_GAIN = 1.0
# Wheel RPM at full throttle (must match MAX_DRIVE_RPM in xrp_raw_sensors.py)
XRP_MAX_RPM = 120
XRP_MAX_SPEED = XRP_MAX_RPM / 60.0 * 2 * math.pi * WHEEL_RADIUS   # m/s
# How fast speed follows throttle, 1/s (10 = ~0.1 s, like the XRP's ramp)
SPEED_RESPONSE = 10.0
# EKF noise: process noise is variance per second (position and heading at full
# speed, scaled down with speed, zero when stopped); measurement noise is variance.
# Encoders and IMU are trusted strongly. Tags are trusted at what a reading is
# really worth (~4 cm, ~6°); trusting them more made the filter jump to every tag
MODEL_POS_VAR = 0.001161            # m^2/s at full speed
MODEL_HEADING_VAR = 0.00302      # rad^2/s at full speed
MODEL_SPEED_VAR = 0.04246          # (m/s)^2/s
ENCODER_SPEED_VAR = 0.001189        # (m/s)^2   (~1 cm/s)
ENCODER_YAW_RATE_VAR = 3.0      # (rad/s)^2
IMU_HEADING_VAR = 6.516e-07          # rad^2     (~0.06 deg)
# Tag noise at TAG_NOISE_REF_M or nearer (more farther away). Raise if the camera
# NIS in pose_overlay.py averages well above 3; lower if far below
CAMERA_POS_VAR = 0.002291      # m^2       (4 cm)
CAMERA_HEADING_VAR = 0.004699   # rad^2   (6 deg)
# Correct turning from the rear wheels' speed difference? Off: the XRP's
# differential sets that split from the steering, so it adds nothing the IMU doesn't
ENCODER_YAW_RATE = False
# The XRP's ticks_ms() wraps around at this
XRP_TICKS_PERIOD_MS = 1 << 30


# How long after a frame is taken it reaches fusion (encode + network + decode).
# Tag poses are moved on by the filter's movement since then. If wrong, the estimate
# lags or leads and the heading is pulled off in bends. Measured from recorded laps
CAMERA_LATENCY_S = 0.17
# Seconds of filter history kept (must exceed CAMERA_LATENCY_S)
POSE_HISTORY_S = 1.0
# True: rewind the filter to when the frame was taken, apply the tag there, and
# re-run the sensor packets since. False: move the tag forward by the filter's
# movement since and apply it now (cheaper)
TAG_RERUN = False
# A small or far tag's angle can flip ~12°. Tag headings further than this from
# the estimate are ignored as probably flipped...
TAG_HEADING_GATE_DEG = 6.0
# ...unless the last TAG_HEADING_WINDOW_S of readings agree (at least
# TAG_HEADING_MIN_READINGS, spread within TAG_HEADING_MAX_SPREAD_DEG). Then the
# estimate is the one that's off, and their median corrects the heading
TAG_HEADING_WINDOW_S = 2.0
TAG_HEADING_MIN_READINGS = 8
TAG_HEADING_MAX_SPREAD_DEG = 4.0
# The IMU heading is trusted far more than a tag's, so the EKF barely moves it.
# Since the IMU's error is a growing offset (drift), each tag heading moves that
# offset this fraction of the way (0.03: ~60% over a 1 s pass of ~30 readings)
TAG_HEADING_GAIN = 0.03
# A consistent difference bigger than this is more likely a mis-mapped tag than
# drift: it's ignored with a warning naming the tag (while parked:
# TAG_PARKED_MAX_HEADING_DEG)...
TAG_HEADING_MAX_CONSISTENT_DEG = 25.0
# ...unless this many different tags show the same steady offset (within
# TAG_RECOVER_AGREE_DEG of each other, within TAG_RECOVER_WINDOW_S). Then the
# estimate is the one that's off (a bad start or a bump), and they correct it. 0 = off
TAG_RECOVER_MIN_TAGS = 2
TAG_RECOVER_WINDOW_S = 10.0
TAG_RECOVER_AGREE_DEG = 10.0
# Until the kart first drives after a start, each tag moves the heading and position
# this fraction of the way, to place the kart during the countdown
TAG_PARKED_GAIN = 0.25
# ...but a steady heading difference bigger than this is ignored while parked. A close
# tag seen from the start can read a steady wrong heading (tag 10 from Track 9's start:
# ~25 deg off), which would leave the kart turned that far once it drives
TAG_PARKED_MAX_HEADING_DEG = 15.0
# Tag corrections are eased into the game's pose over about this long so AR objects
# glide instead of jumping (the filter takes them at once). 0 = no easing
TAG_SMOOTH_S = 0.5
# Tag poses with NIS above this are ignored as bad readings (chi-square 99.9% for
# 3 values). If every tag for CAMERA_RESYNC_S is rejected, the filter is probably
# off, so tags are trusted again
CAMERA_NIS_GATE = 16.27
CAMERA_RESYNC_S = 1.0
# Tags farther than this are ignored (within 1 m they were ~1 cm off; at 1.8 m ~15 cm)
MAX_TAG_DISTANCE_M = 1.005
# Tag noise is multiplied by (distance / TAG_NOISE_REF_M)^2 beyond this distance
# (at 1 m: 25x), since camera error grows about with distance squared
TAG_NOISE_REF_M = 0.2
# IMU heading changes are multiplied by this, if the gyro under-counts turns. To
# measure: drive N full circles, end facing as at the start, read "turned" in the
# [Sensor] line: GYRO_SCALE = N*360 / |turned|
GYRO_SCALE = 1.0
# Once the wheels have been still this long, heading changes are gyro drift and are
# cancelled (the XRP also recalibrates its gyro whenever it's parked)
STILL_AFTER_S = 0.3


def fusion_config():
    """The settings above that fusion_core.FusionCore uses, by name."""
    # (any not defined here use fusion_core.DEFAULT_CONFIG)
    return {k: globals()[k] for k in fusion_core.CONFIG_KEYS if k in globals()}


def camera_mounting():
    """How the camera sits on the kart, for turning detections into tag poses."""
    return {"trans_R_C": trans_R_C.tolist(), "tag_size": TAG_SIZE, "camera_params": list(Camera_params),
            "tag_point_ahead_m": TAG_POINT_AHEAD_OF_REAR_AXLE_M}
