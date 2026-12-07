"""
xrp_raw_sensors.py

Gamepad protocol from laptop:
    [0x55][0x06][1][throttle_byte][2][steer_byte][3][seq]   = 8 bytes
    (seq is echoed back as "ACK,<seq>" for the game's latency measurement)

Sensor packets to the laptop (UDP 5005). The encoders and the IMU each go in
their own packet, sent as soon as that sensor has a new reading:
    ENC,<seq>,<t_ms>,<total_l>,<total_r>,<throttle>,<servo_deg>
        encoder running totals (revolutions), plus the throttle (-1..1) and
        servo angle (deg) being applied, which are the EKF's inputs
    IMU,<seq>,<t_ms>,<heading>
        heading in radians (counter-clockwise, 90° = the start heading)
    seq counts each kind separately; t_ms is time.ticks_ms() when it was read
    (wraps every 2**30 ms)

After a crash/disconnect, plug XRP into USB, open Thonny, and run:
    print(open('/xrp_log.txt').read())
"""

import time, math, network, socket, os, sys
import machine
from machine import Timer
from XRPLib.defaults import *

# ============================================================
# WiFi Config
# ============================================================
# Networks to join, in order of preference. The XRP joins whichever one
# it can see, so the same file works on any of them.
# Open network -> password "" (giving a password to an open network makes
# the Pico W attempt WPA2 and fail).
WIFI_NETWORKS = [
    ("AR-Kart", "cornellcup"),                  # the kart router (2.4 GHz)
    ("XRP-Robot", ""),                          # Pi hotspot (open)
    ("CornellCup-Web", "passwordhere"),
]

# Sensor packets are broadcast to the whole local network, so the laptop's
# IP never needs to be known. The broadcast address is worked out from
# whatever network we joined (10.42.0.255 on the hotspot, 192.168.4.255 on
# CornellCup-Web, ...). Set a fixed string here only to override that.
LAPTOP_BROADCAST_IP = None

SENSOR_PORT = 5005
# Each gamepad packet carries a sequence number; the XRP sends "ACK,<seq>" straight
# back to the laptop's game on this port so it can measure the round-trip time
LATENCY_PORT = 6003
GAMEPAD_PORT = 4002
# How often the encoders and the IMU are read. Each reading that changed is sent
# straight away in its own packet (ENC / IMU, see the top of the file). Together
# they're kept to the 100 packets/s the old combined packet used: every packet
# the XRP sends takes radio time from receiving the gamepad's, and at twice that
# rate gamepad packets were delayed long enough to trip the failsafe
ENC_RATE_HZ = 50
IMU_RATE_HZ = 50
# Each is also sent at least this often when unchanged, so the laptop keeps
# hearing that the kart is standing still
SENSOR_HEARTBEAT_MS = 100
# A heading change smaller than this (radians) isn't a new IMU reading
IMU_MIN_CHANGE_RAD = 0.0005

# ============================================================
# Robot config
# ============================================================
JOYSTICK_DEADBAND = 0.05

# Kept low to limit the motors' current draw (brownout protection)
MAX_DRIVE_RPM = 120

# Throttle ramping (brownout protection) — limits how fast the motor command
# can change. 10.0 per second means 0->full takes ~100 ms; lower it if the
# inrush-current spikes start browning out the power rail. Measured in time, not
# loop passes, so it doesn't change with LOOP_SLEEP_MS.
# Larger value = snappier response but higher current spikes.
THROTTLE_RAMP_PER_SEC = 20.0   # 
# The same, but for slowing down and stopping (10.0 = full -> stopped in ~100 ms).
# The brownouts came from speeding up; braking draws less, but if the LOAD log
# lines show bigger voltage dips when stopping, lower this
THROTTLE_RAMP_DOWN_PER_SEC = 10.0

# Main loop pause between passes. Gamepad packets are read once per pass,
# so this is the most a new command waits on the XRP before it's applied
LOOP_SLEEP_MS = 1

ENCODER_PERCENT_OFFSET = 1/0.95 # based on empirical data gathered (the encoders seem to report about 5% less distance than actually traveled)


# Servo angle the kart drives straight at (the joystick centred sends the servo
# here, and the differential takes it as straight ahead), and how far either
# side full lock is. Change the centre here only; laptop_fusion.py's
# SERVO_CENTER_DEG must be set to the same value
STEER_CENTER_DEG = 100.0
STEER_RANGE_DEG = 40

# ============================================================
# Electronic differential
# ============================================================
# Both rear wheels used to be driven at the same speed, but in a turn the inner
# wheel's path is shorter than the outer one's, so one of them had to slip (the
# encoders read ~20% fast at full lock). Each wheel is now driven at the speed
# its own path needs, like a car's differential:
#     left  = speed * (1 - DIFF_GAIN * CAR_WIDTH / 2 * k)
#     right = speed * (1 + DIFF_GAIN * CAR_WIDTH / 2 * k)
# k = how sharply the kart is turning (1 / turn radius at the middle of the rear
# axle, + = left), from the servo angle: its offset from the angle the kart
# drives straight at, times the steering ratio (front-wheel angle per servo
# angle), which comes from the turning circle measured at full lock. The middle
# of the axle still moves at the throttle's speed; only the split between the
# wheels changes. If the outer wheel would need more than MAX_DRIVE_RPM, both
# are scaled down together, keeping the split
# DIFF_GAIN: 0 = off (both wheels the same, as before); 1 = full differential.
# Keep DIFF_GAIN the same as laptop_fusion.py's (its model needs to know the
# outer wheel's limit slows the kart in sharp full-throttle turns)
DIFF_GAIN = 1.0
WHEELBASE = 0.13643          # m, rear axle to front axle
CAR_WIDTH = 0.11928          # m, between the two rear wheels
SERVO_CENTER_DEG = STEER_CENTER_DEG   # straight ahead (set above)
# The turning circle measured at full lock: the diameter the middle of the rear
# axle drove, with the servo this far from SERVO_CENTER_DEG
# (the same values as laptop_fusion.py, which the digital-twin fit used)
FULL_LOCK_TURN_DIAMETER_M = 0.75
FULL_LOCK_SERVO_DEG = 40.0
STEER_RATIO = math.atan(WHEELBASE / (FULL_LOCK_TURN_DIAMETER_M / 2)) / math.radians(FULL_LOCK_SERVO_DEG)
STEER_SIGN = 1.0             # +1: a servo angle below the centre turns the kart right

# Steering ramping (brownout protection) — limits how fast the servo is told
# to move, since a servo snapping across its range draws a burst of current.
# 800 deg/s means center -> full lock (60 deg) takes ~75 ms, and full left ->
# full right (120 deg) takes ~150 ms, close to how fast the servo itself turns.
# Larger value = snappier steering.
STEER_RAMP_DEG_PER_SEC = 800.0

GAMEPAD_HEADER = 0x55
# The first laptop to send gamepad packets gets control. Packets from any other
# laptop are ignored until the controlling one has been quiet this long, then
# whichever laptop sends next takes over. (Motors still stop after
# GAMEPAD_TIMEOUT_MS; this only decides who may drive next.)
CONTROL_LEASE_MS = 1000
# No gamepad packet for this long = connection lost, motors stop. The game sends
# every frame (~17 ms), so this is roughly 18 missed packets in a row
GAMEPAD_TIMEOUT_MS = 300
# How often the failsafe timer checks for a lost connection
FAILSAFE_CHECK_MS = 50

# ============================================================
# Hardware watchdog
# ============================================================
# Reboots the board (which stops the motors) if the script stops checking in,
# e.g. if the WiFi driver hangs. Once started it can't be stopped, so after
# stopping the script from XRPCode/Thonny, run it again or the board resets.
# Set False while uploading or debugging.
WATCHDOG_ENABLED = True
WATCHDOG_TIMEOUT_MS = 8000   # the RP2040 maximum is ~8.3 s

# ============================================================
# Silent-failure detection
# ============================================================
DEAF_THRESHOLD_MS = 2000
DEAF_SEND_ERRORS_MIN = 5
HEARTBEAT_EVERY_MS = 5000

# ============================================================
# Battery voltage logging (to catch brownouts)
# ============================================================
# Voltage is sampled this often and the lowest reading is kept, so short dips
# between log lines still show up as "min"
VOLTAGE_SAMPLE_MS = 20
# While |throttle| is above this, a LOAD line is logged every LOAD_LOG_EVERY_MS,
# so the last lines before a brownout reset show how far the voltage fell
LOAD_LOG_THROTTLE = 0.5
LOAD_LOG_EVERY_MS = 500

# ============================================================
# Logging
# ============================================================
LOG_PATH = "/xrp_log.txt"
LOG_MAX_BYTES = 50 * 1024
LOG_TO_PRINT = True
LOG_TO_FILE = True
# Lines are kept in memory and written to flash at most this often (warnings and
# errors immediately). Each flash write can stall the loop for tens of ms, which
# delays gamepad commands. Trade-off: a sudden power loss can drop the last ~1 s
LOG_FLUSH_MS = 1000
# Even buffered, a flash write freezes the XRP for ~100-200 ms, which delays and
# drops gamepad packets. So while the kart is being driven (and for DRIVE_IDLE_MS
# after the last throttle/steering) nothing is written to flash; lines wait in
# memory and are saved once it's still. Errors are always saved right away.
# Set True to save while driving too, e.g. to catch the voltage readings right
# before a brownout, at the cost of those freezes
LOG_WHILE_DRIVING = False
DRIVE_IDLE_MS = 2000
# Most lines kept in memory while waiting; the oldest INFO lines are dropped first
LOG_BUFFER_MAX_LINES = 100

_log_file = None
_boot_time_ms = time.ticks_ms()


# Whether the last run wrote its shutdown marker. False means it ended by power
# loss, brownout, watchdog reset or a hard crash. None = no log yet
_previous_clean = None

def _check_previous_shutdown(size):
    global _previous_clean
    try:
        with open(LOG_PATH, "r") as f:
            f.seek(max(0, size - 4096))
            tail = f.read()
        last_boot = tail.rfind("=== boot")
        if last_boot >= 0:
            _previous_clean = "=== shutdown ===" in tail[last_boot:]
    except Exception:
        pass

def _log_init():
    global _log_file
    if not LOG_TO_FILE:
        return
    try:
        try:
            size = os.stat(LOG_PATH)[6]
            _check_previous_shutdown(size)
            if size > LOG_MAX_BYTES:
                try:
                    with open(LOG_PATH, "r") as f:
                        f.seek(max(0, size - LOG_MAX_BYTES // 2))
                        f.readline()
                        keep = f.read()
                    with open(LOG_PATH, "w") as f:
                        f.write("=== rotated ===\n")
                        f.write(keep)
                except Exception:
                    open(LOG_PATH, "w").close()
        except OSError:
            pass

        _log_file = open(LOG_PATH, "a")
        _log_file.write("\n=== boot at ms_since_epoch={} ===\n".format(time.ticks_ms()))
        _log_file.flush()
    except Exception as e:
        print("Could not open log file:", e)
        _log_file = None


_log_buffer = []
_last_log_flush = time.ticks_ms()

def flush_log():
    """Write buffered log lines to flash."""
    global _last_log_flush
    _last_log_flush = time.ticks_ms()
    if _log_file is None or not _log_buffer:
        return
    try:
        _log_file.write("".join(_log_buffer))
        _log_file.flush()
    except Exception as e:
        print("log write failed:", e)
    del _log_buffer[:]

_last_drive_ms = None

def note_driving():
    """Called while throttle or steering is in use."""
    global _last_drive_ms
    _last_drive_ms = time.ticks_ms()

def _holding_log():
    """True while flash writes should wait because the kart is being driven."""
    return (not LOG_WHILE_DRIVING and _last_drive_ms is not None
            and time.ticks_diff(time.ticks_ms(), _last_drive_ms) < DRIVE_IDLE_MS)

def _trim_log_buffer():
    while len(_log_buffer) > LOG_BUFFER_MAX_LINES:
        for i, line in enumerate(_log_buffer):
            if " INFO  " in line:
                del _log_buffer[i]
                break
        else:
            del _log_buffer[0]

def flush_log_if_due():
    if _log_buffer and not _holding_log() and time.ticks_diff(time.ticks_ms(), _last_log_flush) >= LOG_FLUSH_MS:
        flush_log()

def log(level, tag, msg):
    elapsed_s = time.ticks_diff(time.ticks_ms(), _boot_time_ms) / 1000.0
    line = "[{:8.3f}s {} {}] {}".format(elapsed_s, level, tag, msg)
    if LOG_TO_PRINT:
        print(line)
    if LOG_TO_FILE and _log_file is not None:
        _log_buffer.append(line + "\n")
        _trim_log_buffer()
        if level == "ERROR":
            flush_log()                      # always saved right away
        elif level != "INFO " and not _holding_log():
            flush_log()                      # warnings right away, unless driving
        else:
            flush_log_if_due()


def log_info(tag, msg):  log("INFO ", tag, msg)
def log_warn(tag, msg):  log("WARN ", tag, msg)
def log_error(tag, msg): log("ERROR", tag, msg)


# ============================================================
# Watchdog, reset cause and battery helpers
# ============================================================
_wdt = None

def start_watchdog():
    global _wdt
    if not WATCHDOG_ENABLED:
        log_info("WDT", "watchdog disabled")
        return
    try:
        _wdt = machine.WDT(timeout=WATCHDOG_TIMEOUT_MS)
        log_info("WDT", "watchdog on ({} ms)".format(WATCHDOG_TIMEOUT_MS))
    except Exception as e:
        log_warn("WDT", "could not start watchdog: " + str(e))

def feed_watchdog():
    if _wdt is not None:
        _wdt.feed()

def sleep_fed(seconds):
    """time.sleep that keeps feeding the watchdog, for the long waits."""
    end = time.ticks_add(time.ticks_ms(), int(seconds * 1000))
    while time.ticks_diff(end, time.ticks_ms()) > 0:
        feed_watchdog()
        time.sleep_ms(min(200, max(1, time.ticks_diff(end, time.ticks_ms()))))
    feed_watchdog()

def reset_cause_name():
    try:
        cause = machine.reset_cause()
    except Exception:
        return "unknown"
    names = {}
    for name in ("PWRON_RESET", "WDT_RESET", "HARD_RESET", "SOFT_RESET", "DEEPSLEEP_RESET"):
        if hasattr(machine, name):
            names[getattr(machine, name)] = name
    # A brownout on the RP2040 shows up as a power-on reset
    return names.get(cause, str(cause))

# Older XRPLib has no get_battery_voltage(), so read the board's battery-sense
# pin directly, the same way newer XRPLib does: 0-65535 maps to 0-14 V
_vin_adc = None
battery_source = "none"

def _init_battery_sense():
    global _vin_adc, battery_source
    if hasattr(board, "get_battery_voltage"):
        battery_source = "XRPLib"
        return
    if "NanoXRP" in getattr(sys.implementation, "_machine", ""):
        # On the NanoXRP this pin is shared with the WiFi chip; reading it would break WiFi
        battery_source = "none (NanoXRP)"
        return
    for pin in ("BOARD_VIN_MEASURE", 28):   # named pin, else GPIO28 (older Beta boards)
        try:
            _vin_adc = machine.ADC(machine.Pin(pin))
            battery_source = "ADC pin {}".format(pin)
            return
        except Exception:
            pass

def battery_voltage():
    """Battery voltage in volts, or None if it can't be measured."""
    try:
        if battery_source == "XRPLib":
            return board.get_battery_voltage()
        if _vin_adc is not None:
            return _vin_adc.read_u16() / ((1024 * 64) / 14)
    except Exception:
        pass
    return None

def battery_str(v=None):
    if v is None:
        v = battery_voltage()
    return "{:.2f}V".format(v) if v is not None else "n/a"

# ============================================================
# Heading helpers
# ============================================================
HEADING_SIGN = 1.0
# Heading reported at startup: 90°, the start heading in fusion's map frame.
# (Gyro drift is corrected below while parked, and by fusion from the AprilTags.)
HEADING_OFFSET = math.pi/2

def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi

def clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


def wheel_rpms(throttle, servo_deg):
    """(left, right) wheel speeds in RPM for this throttle (-1..1) and servo
    angle, with the electronic differential (see DIFF_GAIN)."""
    rpm = clamp(throttle, -1.0, 1.0) * MAX_DRIVE_RPM
    off = math.radians(servo_deg - SERVO_CENTER_DEG)
    wheel = clamp(STEER_RATIO * off, -1.39, 1.39)    # front-wheel angle, kept short of 80 deg
    k = STEER_SIGN * math.tan(wheel) / WHEELBASE       # curvature, + = turning left
    a = clamp(DIFF_GAIN * CAR_WIDTH / 2 * k, -0.9, 0.9)
    left, right = rpm * (1 - a), rpm * (1 + a)
    top = max(abs(left), abs(right))
    if top > MAX_DRIVE_RPM:
        left *= MAX_DRIVE_RPM / top
        right *= MAX_DRIVE_RPM / top
    return left, right


def imu_heading_rad():
    roll_deg = imu.get_roll()
    return wrap_pi( HEADING_OFFSET - (HEADING_SIGN * math.radians(roll_deg)))


# ============================================================
# Gyro recalibration while parked
# ============================================================
# The boot calibration is off if the XRP moved during it, and then the heading
# drifts steadily (~9°/s seen). Whenever the wheels haven't turned for
# RECAL_WINDOW_S, the heading change over that time is that error, so it's added
# to the gyro offset XRPLib subtracts. imu.calibrate() can't be used for this:
# it blocks for seconds and stops the heading updates meanwhile
RECAL_WINDOW_S = 2.0
# Measuring starts this long after the wheels stop, so the kart rocking or
# sliding as it stops isn't taken for gyro error
RECAL_SETTLE_S = 0.5
# A bigger turn than this while the wheels are still is someone turning the
# kart by hand, not gyro error, so it's ignored
RECAL_MAX_DEG_PER_S = 20.0
# Index of get_roll()'s axis in XRPLib's gyro_offsets
HEADING_GYRO_AXIS = 1

_recal_still_ms = None
_recal_start_ms = None
_recal_start_roll = 0.0
_recal_enc = None

def recalibrate_gyro_if_still(total_l, total_r, driving):
    """Called with the encoder totals on every sensor packet."""
    global _recal_still_ms, _recal_start_ms, _recal_start_roll, _recal_enc
    now = time.ticks_ms()
    if driving or (total_l, total_r) != _recal_enc:
        # moving: start over once it stops
        _recal_enc = (total_l, total_r)
        _recal_still_ms = now
        return
    if time.ticks_diff(now, _recal_still_ms) < RECAL_SETTLE_S * 1000:
        # still settling: the window starts from here
        _recal_start_ms = now
        _recal_start_roll = imu.get_roll()
        return
    elapsed_s = time.ticks_diff(now, _recal_start_ms) / 1000.0
    if elapsed_s < RECAL_WINDOW_S:
        return
    roll = imu.get_roll()
    rate = (roll - _recal_start_roll) / elapsed_s   # deg/s
    _recal_start_ms = now
    _recal_start_roll = roll
    if abs(rate) > RECAL_MAX_DEG_PER_S:
        return
    try:
        imu.gyro_offsets[HEADING_GYRO_AXIS] += rate * 1000.0   # offsets are in mdps
    except Exception:
        return
    if abs(rate) > 0.5:
        log_info("IMU", "recalibrated while parked: heading was drifting {:+.1f} deg/s".format(rate))


# ============================================================
# Joystick state
# ============================================================
joy_x = 0.0
joy_y = 0.0
gamepad_active = False
gamepad_last_recv = 0
gamepad_ever_received = False
# Sequence number of the last gamepad packet (idx 3), or None if the game didn't send one
gamepad_seq = None

def parse_gamepad_bytes(data):
    """Parse [0x55][n*2][idx,val,idx,val,...].
    Idx 1 = throttle, idx 2 = steer, idx 3 = sequence number (for latency)."""
    global joy_x, joy_y, gamepad_active, gamepad_last_recv, gamepad_ever_received, gamepad_seq
    if len(data) < 2 or data[0] != GAMEPAD_HEADER:
        return False
    if len(data) != data[1] + 2:
        return False
    new_throttle = None
    new_steer = None
    gamepad_seq = None
    for i in range(2, data[1] + 2, 2):
        idx = data[i]
        val = data[i + 1] / 127.5 - 1.0
        if idx == 1:
            new_throttle = val
        elif idx == 2:
            new_steer = val
        elif idx == 3:
            gamepad_seq = data[i + 1]
    if new_throttle is not None:
        joy_y = -round(new_throttle, 2)
    if new_steer is not None:
        joy_x = -round(new_steer, 2)
    gamepad_active = True
    gamepad_last_recv = time.ticks_ms()
    gamepad_ever_received = True
    return True


# ============================================================
# WiFi
# ============================================================
wlan = network.WLAN(network.STA_IF)

# 0xa11140 is the Pico W's "no power saving" setting (PM_NONE in newer firmware)
WIFI_PM_NONE = getattr(network.WLAN, "PM_NONE", 0xa11140)

def disable_wifi_power_save():
    """Keep the radio awake. With power saving on it naps between access
    point beacons, which can delay incoming gamepad packets by tens of ms."""
    try:
        wlan.config(pm=WIFI_PM_NONE)
        log_info("WIFI", "power saving off")
    except Exception as e:
        log_warn("WIFI", "could not turn off power saving: " + str(e))

def stop_drive():
    # set_speed(0) cancels XRPLib's speed controller. set_effort(0) alone does
    # NOT: the controller's background timer keeps driving at the last target
    # speed, which is why the kart used to keep going after losing connection.
    motor_three.set_speed(0)
    motor_four.set_speed(0)
    # set_speed(0) doesn't clear the controller's memory, though. Left in place,
    # the next start begins with the push built up before the stop (forward
    # while trying to reverse, so it hesitates), and the first update counts the
    # whole pause as one step, which can wind it to full power (the kart surging
    # past the throttle). Cleared, every start begins fresh
    motor_three.speedController.clear_history()
    motor_four.speedController.clear_history()

def stop_motors():
    stop_drive()
    servo_three.set_angle(STEER_CENTER_DEG)


# ============================================================
# Connection-loss failsafe
# ============================================================
# Runs on its own timer, so it stops the kart even while the main loop is
# stuck (e.g. blocked for seconds reconnecting to WiFi).
failsafe_tripped = False
# The laptop currently in control, set by main()
controller_ip = None

def _failsafe_check(_timer):
    global gamepad_active, joy_x, joy_y, failsafe_tripped
    if gamepad_active and time.ticks_diff(time.ticks_ms(), gamepad_last_recv) > GAMEPAD_TIMEOUT_MS:
        gamepad_active = False
        joy_x = 0.0
        joy_y = 0.0
        stop_motors()
        failsafe_tripped = True   # logged by the main loop, not here in the timer callback


def hard_wifi_reset():
    log_warn("WIFI", "performing hard chip reset")
    try:
        wlan.disconnect()
    except Exception as e:
        log_warn("WIFI", "disconnect during reset: " + str(e))
    try:
        wlan.active(False)
    except Exception as e:
        log_warn("WIFI", "active(False) failed: " + str(e))
    sleep_fed(1)
    try:
        wlan.active(True)
    except Exception as e:
        log_error("WIFI", "active(True) failed: " + str(e))
    sleep_fed(1)


def pick_network(attempt):
    """Return (ssid, password) of a configured network that's in range.
    If scanning fails, just rotate through the list."""
    try:
        visible = set()
        for entry in wlan.scan():
            try:
                visible.add(entry[0].decode())
            except Exception:
                pass
        for ssid, pw in WIFI_NETWORKS:
            if ssid in visible:
                return ssid, pw
        log_warn("WIFI", "none of {} in range".format([n[0] for n in WIFI_NETWORKS]))
    except Exception as e:
        log_warn("WIFI", "scan failed: " + str(e))
    return WIFI_NETWORKS[attempt % len(WIFI_NETWORKS)]


def connect_wifi():
    wlan.active(True)
    if wlan.isconnected():
        ip = wlan.ifconfig()[0]
        log_info("WIFI", "Already connected, IP=" + ip)
        disable_wifi_power_save()
        return ip

    sleep_fed(2)

    for attempt in range(20):
        try:
            wlan.disconnect()
        except Exception as e:
            log_warn("WIFI", "disconnect raised: " + str(e))
        sleep_fed(1)

        ssid, pw = pick_network(attempt)
        log_info("WIFI", "trying '" + ssid + "'")
        try:
            if pw:
                wlan.connect(ssid, pw)
            else:
                wlan.connect(ssid)   # open network: no key at all
        except Exception as e:
            log_error("WIFI", "connect raised: " + str(e))
            sleep_fed(2)
            continue

        start = time.time()
        while not wlan.isconnected():
            if time.time() - start > 8:
                break
            sleep_fed(0.5)

        if wlan.isconnected():
            ip = wlan.ifconfig()[0]
            log_info("WIFI", "Connected to '{}' attempt={} IP={}".format(
                ssid, attempt + 1, ip))
            disable_wifi_power_save()
            return ip

        s = wlan.status()
        log_warn("WIFI", "attempt {} on '{}' failed status={}".format(attempt + 1, ssid, s))
        sleep_fed(3)

    log_error("WIFI", "All connection attempts failed!")
    return None


def broadcast_ip():
    """Broadcast address of the network we're on: ip | ~netmask."""
    if LAPTOP_BROADCAST_IP:
        return LAPTOP_BROADCAST_IP
    try:
        ip, mask = wlan.ifconfig()[0:2]
        ip_p = [int(x) for x in ip.split(".")]
        mask_p = [int(x) for x in mask.split(".")]
        return ".".join(str(a | (255 - m)) for a, m in zip(ip_p, mask_p))
    except Exception as e:
        log_warn("WIFI", "broadcast calc failed ({}), using 255.255.255.255".format(e))
        return "255.255.255.255"


def check_wifi():
    if wlan.isconnected():
        return True
    s = wlan.status()
    try:
        ifc = wlan.ifconfig()
    except Exception:
        ifc = ("?", "?", "?", "?")
    log_warn("WIFI", "lost connection! status={} ifconfig={}".format(s, ifc))
    stop_motors()
    board.led_on()
    ip = connect_wifi()
    board.led_off()
    if ip:
        log_info("WIFI", "reconnected at " + ip)
        return "reconnected"
    log_error("WIFI", "reconnect FAILED")
    return False


def force_recover():
    log_warn("WIFI", "force_recover triggered")
    stop_motors()
    board.led_on()
    hard_wifi_reset()
    ip = connect_wifi()
    board.led_off()
    if ip:
        log_info("WIFI", "force_recover succeeded at " + ip)
        return True
    log_error("WIFI", "force_recover FAILED")
    return False


# ============================================================
# Sockets
# ============================================================
def create_sockets():
    sock_send = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock_send.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    except Exception as e:
        log_warn("SOCK", "SO_BROADCAST failed: " + str(e))
    sock_recv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock_recv.bind(("0.0.0.0", GAMEPAD_PORT))
    sock_recv.setblocking(False)
    return sock_send, sock_recv


# ============================================================
# Boot
# ============================================================
_log_init()
_init_battery_sense()
log_info("BOOT", "starting xrp_raw_sensors.py (MAX_RPM={}, ramp={}/s up {}/s down, steer {} deg/s, encoders {} Hz, IMU {} Hz, differential {})".format(
    MAX_DRIVE_RPM, THROTTLE_RAMP_PER_SEC, THROTTLE_RAMP_DOWN_PER_SEC, STEER_RAMP_DEG_PER_SEC, ENC_RATE_HZ, IMU_RATE_HZ, DIFF_GAIN))
log_info("BOOT", "reset cause={} battery={} previous run {}".format(
    reset_cause_name(), battery_str() + " (" + battery_source + ")",
    "unknown (no log)" if _previous_clean is None else
    "shut down cleanly" if _previous_clean else
    "did NOT shut down cleanly (power loss/brownout, watchdog or crash)"))

log_info("IMU", "calibrating (keep XRP still)")
try:
    imu.calibrate(3, 0)
    log_info("IMU", "calibration done")
except Exception as e:
    log_error("IMU", "calibration FAILED: " + str(e))

motor_three.reset_encoder_position()
motor_four.reset_encoder_position()
log_info("MOTOR", "encoders reset")

failsafe_timer = Timer(-1)
failsafe_timer.init(period=FAILSAFE_CHECK_MS, mode=Timer.PERIODIC, callback=_failsafe_check)
log_info("MOTOR", "connection-loss failsafe on ({} ms timeout)".format(GAMEPAD_TIMEOUT_MS))

# Started after the 3 s IMU calibration; fed in the main loop and in every long wait
start_watchdog()

# ============================================================
# Main loop
# ============================================================
def main():
    global joy_x, joy_y, gamepad_active, gamepad_last_recv, failsafe_tripped
    global controller_ip

    # The throttle currently applied to the motors, ramped toward joy_y
    # rather than jumping to it (brownout protection)
    applied_throttle = 0.0
    # Likewise the steering angle currently sent to the servo
    applied_steer = STEER_CENTER_DEG
    last_loop = time.ticks_ms()

    # The laptop currently in control (first come, first served, see
    # CONTROL_LEASE_MS). While it's driving, sensor packets go straight to it
    # instead of being broadcast
    controller_ip = None
    controller_last = time.ticks_ms()
    last_ignored_log = None

    ip = connect_wifi()
    if ip is None:
        log_error("MAIN", "no WiFi, aborting")
        return

    for i in range(3):
        board.led_on(); sleep_fed(0.15)
        board.led_off(); sleep_fed(0.15)

    sock_send, sock_recv = create_sockets()
    dest = (broadcast_ip(), SENSOR_PORT)

    enc_interval_ms = 1000 // ENC_RATE_HZ
    imu_interval_ms = 1000 // IMU_RATE_HZ
    last_enc_read = time.ticks_ms()
    # the IMU starts half an interval later, so the two take turns
    last_imu_read = time.ticks_add(last_enc_read, imu_interval_ms // 2 - imu_interval_ms)
    # what was last sent, and when (for SENSOR_HEARTBEAT_MS)
    last_enc_sent = None
    last_imu_sent = None
    last_enc_send = last_imu_send = time.ticks_ms()
    last_wifi_check = time.ticks_ms()
    last_heartbeat = time.ticks_ms()

    send_count = 0
    error_count = 0
    consecutive_send_errors = 0

    # Lowest battery voltage since the last LOAD line / heartbeat
    v_min_load = None
    v_min_heart = None
    last_v_sample = time.ticks_ms()

    # Connection quality since the last heartbeat: longest gap between gamepad
    # packets, packets received, and how many times the motors were stopped for
    # lost connection
    gp_gap_max = 0
    gp_rx_count = 0
    gp_stops = 0
    last_gp_rx = None

    # ENC packets carry the encoders' running totals and a packet number, and the
    # laptop works out the change itself. A packet Wi-Fi drops then loses no
    # distance (the next one's totals include it), and late or repeated packets
    # can be spotted. (The encoders are never reset while running: XRPLib's speed
    # controller measures speed from the count every 20 ms, and resetting it
    # underneath that made the motors ignore the commanded speed)
    enc_seq = 0
    imu_seq = 0
    last_load_log = time.ticks_ms()

    log_info("LOOP", "streaming encoders ({} Hz) and IMU ({} Hz) to {}".format(ENC_RATE_HZ, IMU_RATE_HZ, dest))

    while True:
        now = time.ticks_ms()
        # Capped so a long pause (WiFi connect/reconnect) can't let the ramps jump in one step
        loop_dt_s = min(0.05, time.ticks_diff(now, last_loop) / 1000.0)
        last_loop = now

        # ---- Battery voltage sampling ----
        if time.ticks_diff(now, last_v_sample) >= VOLTAGE_SAMPLE_MS:
            last_v_sample = now
            v = battery_voltage()
            if v is not None:
                v_min_load = v if v_min_load is None else min(v_min_load, v)
                v_min_heart = v if v_min_heart is None else min(v_min_heart, v)
            if abs(applied_throttle) > LOAD_LOG_THROTTLE and time.ticks_diff(now, last_load_log) >= LOAD_LOG_EVERY_MS:
                last_load_log = now
                log_info("LOAD", "thr={:.2f} batt={} min={}".format(
                    applied_throttle, battery_str(v), battery_str(v_min_load) if v_min_load is not None else "n/a"))
                v_min_load = None

        # ---- Periodic heartbeat ----
        if time.ticks_diff(now, last_heartbeat) > HEARTBEAT_EVERY_MS:
            last_heartbeat = now
            try:
                s = wlan.status()
                connected = wlan.isconnected()
                gp_age_ms = time.ticks_diff(now, gamepad_last_recv) if gamepad_ever_received else -1
                log_info("HEART",
                    "alive sent={} err={} cse={} wifi_status={} connected={} gp_age={}ms gp_active={} thr={:.2f} ctrl={} batt={} min={} gp_pkts={} gp_max_gap={}ms gp_stops={}".format(
                        send_count, error_count, consecutive_send_errors,
                        s, connected, gp_age_ms, gamepad_active, applied_throttle,
                        controller_ip, battery_str(),
                        battery_str(v_min_heart) if v_min_heart is not None else "n/a",
                        gp_rx_count, gp_gap_max, gp_stops))
                v_min_heart = None
                gp_gap_max = 0
                gp_rx_count = 0
                gp_stops = 0
            except Exception as e:
                log_warn("HEART", "status read failed: " + str(e))

        # ---- WiFi check every 2s ----
        if time.ticks_diff(now, last_wifi_check) > 2000:
            last_wifi_check = now

            status = check_wifi()
            if not status:
                stop_motors()
                applied_throttle = 0.0
                sleep_fed(2)
                continue
            if status == "reconnected":
                try: sock_send.close()
                except: pass
                try: sock_recv.close()
                except: pass
                sock_send, sock_recv = create_sockets()
                dest = (broadcast_ip(), SENSOR_PORT)
                log_info("LOOP", "sending to {}".format(dest))
                consecutive_send_errors = 0
                continue

            # Silent failure detection — requires both gamepad-quiet
            # AND active send errors to avoid false alarms when the
            # user just lets go of the controller.
            if gamepad_ever_received and consecutive_send_errors >= DEAF_SEND_ERRORS_MIN:
                gp_age = time.ticks_diff(now, gamepad_last_recv)
                if gp_age > DEAF_THRESHOLD_MS:
                    log_error("WIFI",
                        "SILENT FAILURE: gp_age={}ms send_errs={} wlan.isconnected={} status={}".format(
                            gp_age, consecutive_send_errors, wlan.isconnected(), wlan.status()))
                    if force_recover():
                        try: sock_send.close()
                        except: pass
                        try: sock_recv.close()
                        except: pass
                        sock_send, sock_recv = create_sockets()
                        dest = (broadcast_ip(), SENSOR_PORT)
                        consecutive_send_errors = 0
                        gamepad_last_recv = time.ticks_ms()
                        gamepad_active = False
                        applied_throttle = 0.0
                    else:
                        stop_motors()
                        applied_throttle = 0.0
                        sleep_fed(2)
                    continue

            # Pure send-error escalation
            if consecutive_send_errors >= 10:
                log_error("WIFI",
                    "many send errors ({}) while wlan.isconnected={}; force recover".format(
                        consecutive_send_errors, wlan.isconnected()))
                if force_recover():
                    try: sock_send.close()
                    except: pass
                    try: sock_recv.close()
                    except: pass
                    sock_send, sock_recv = create_sockets()
                    dest = (broadcast_ip(), SENSOR_PORT)
                    consecutive_send_errors = 0
                continue

        # ---- Receive gamepad ----
        try:
            while True:
                data, addr = sock_recv.recvfrom(64)
                sender = addr[0]
                t_rx = time.ticks_ms()
                lease_held = (controller_ip is not None
                              and time.ticks_diff(t_rx, controller_last) < CONTROL_LEASE_MS)
                if lease_held and sender != controller_ip:
                    # another laptop is already driving
                    if last_ignored_log is None or time.ticks_diff(t_rx, last_ignored_log) > 5000:
                        last_ignored_log = t_rx
                        log_warn("CTRL", "ignoring {} ({} is in control)".format(sender, controller_ip))
                    continue
                if parse_gamepad_bytes(data):
                    if sender != controller_ip:
                        log_info("CTRL", "control taken by " + sender)
                        controller_ip = sender
                    controller_last = t_rx
                    gp_rx_count += 1
                    if last_gp_rx is not None:
                        gp_gap_max = max(gp_gap_max, time.ticks_diff(t_rx, last_gp_rx))
                    last_gp_rx = t_rx
                    # echo the sequence number straight back to the game for its latency measurement
                    if gamepad_seq is not None:
                        try:
                            sock_send.sendto("ACK,{}".format(gamepad_seq).encode(), (sender, LATENCY_PORT))
                        except OSError:
                            pass
        except OSError:
            pass

        # ---- Gamepad input timeout ----
        if gamepad_active and time.ticks_diff(now, gamepad_last_recv) > GAMEPAD_TIMEOUT_MS:
            gamepad_active = False
            joy_x = 0.0
            joy_y = 0.0
            stop_motors()
            applied_throttle = 0.0
            gp_stops += 1
            log_warn("GAMEPAD", "input timeout, motors stopped")
        if failsafe_tripped:
            failsafe_tripped = False
            applied_throttle = 0.0
            gp_stops += 1
            log_warn("GAMEPAD", "connection lost, failsafe stopped motors")

        # ---- Apply commands, with throttle ramping ----
        # (only while connected: on connection loss the motors stop at once)
        if gamepad_active:

            ## DIFFERENTIAL DRIVE 2 BELOW ##

            # servo_three.set_angle(STEER_CENTER_DEG)

            # target = max(-1.0, min(1.0, joy_y))
            # target3 = max(-1.0, min(1.0, joy_x))
            # slowing down (toward zero) and speeding up each have their own ramp
            # slowing = (applied_throttle > 0 and target < applied_throttle) or \
            #             (applied_throttle < 0 and target > applied_throttle)
            # ramp = THROTTLE_RAMP_DOWN_PER_SEC if slowing else THROTTLE_RAMP_PER_SEC
            # max_step = ramp * loop_dt_s
            # new_throttle = applied_throttle + max(-max_step, min(max_step, target - applied_throttle))
            # # when reversing, the slowing ramp only goes as far as stopped (which
            # # clears the speed controllers, below); the other direction then
            # # builds up at the speeding-up rate
            # if slowing and new_throttle * applied_throttle < 0:
            #     new_throttle = 0.0
            # applied_throttle = new_throttle

            # if abs(applied_throttle) < JOYSTICK_DEADBAND:
            # #     stop_drive()
            # # else:
            # target_rpm = clamp(target, -1.0, 1.0) * MAX_DRIVE_RPM
            # target_rpm3 = clamp(target3, -1.0, 1.0) * MAX_DRIVE_RPM
            # motor_three.set_speed(target_rpm3)
            # motor_four.set_speed(target_rpm)


            # if abs(applied_throttle) >= JOYSTICK_DEADBAND or abs(applied_steer - STEER_CENTER_DEG) > 1.0:
            #     note_driving()

            # # ## DIFFERENTIAL DRIVE 1 BELOW ##

            # servo_three.set_angle(STEER_CENTER_DEG)

            # target = max(-1.0, min(1.0, joy_y))
            # # slowing down (toward zero) and speeding up each have their own ramp
            # slowing = (applied_throttle > 0 and target < applied_throttle) or \
            #           (applied_throttle < 0 and target > applied_throttle)
            # ramp = THROTTLE_RAMP_DOWN_PER_SEC if slowing else THROTTLE_RAMP_PER_SEC
            # max_step = ramp * loop_dt_s
            # new_throttle = applied_throttle + max(-max_step, min(max_step, target - applied_throttle))
            # # when reversing, the slowing ramp only goes as far as stopped (which
            # # clears the speed controllers, below); the other direction then
            # # builds up at the speeding-up rate
            # if slowing and new_throttle * applied_throttle < 0:
            #     new_throttle = 0.0
            # applied_throttle = new_throttle

            # if abs(applied_throttle) < JOYSTICK_DEADBAND:
            #     stop_drive()
            # else:
            #     turning = max(-1.0, min(1.0, joy_x)) * (MAX_DRIVE_RPM/2)
            #     target_rpm = clamp(applied_throttle, -1.0, 1.0) * MAX_DRIVE_RPM
            #     motor_three.set_speed(target_rpm - turning)
            #     motor_four.set_speed(target_rpm + turning)


            # if abs(applied_throttle) >= JOYSTICK_DEADBAND or abs(applied_steer - STEER_CENTER_DEG) > 1.0:
            #     note_driving()

            # ## ACKERMANN BELOW ##

            target = max(-1.0, min(1.0, joy_y))
            # slowing down (toward zero) and speeding up each have their own ramp
            slowing = (applied_throttle > 0 and target < applied_throttle) or \
                      (applied_throttle < 0 and target > applied_throttle)
            ramp = THROTTLE_RAMP_DOWN_PER_SEC if slowing else THROTTLE_RAMP_PER_SEC
            max_step = ramp * loop_dt_s
            new_throttle = applied_throttle + max(-max_step, min(max_step, target - applied_throttle))
            # when reversing, the slowing ramp only goes as far as stopped (which
            # clears the speed controllers, below); the other direction then
            # builds up at the speeding-up rate
            if slowing and new_throttle * applied_throttle < 0:
                new_throttle = 0.0
            applied_throttle = new_throttle

            if abs(applied_throttle) < JOYSTICK_DEADBAND:
                stop_drive()
            else:
                # each rear wheel at the speed its path through the turn needs
                rpm_l, rpm_r = wheel_rpms(applied_throttle, applied_steer)
                motor_three.set_speed(rpm_l)    # left (total_l)
                motor_four.set_speed(rpm_r)     # right (total_r)

            steer_norm = max(-1.0, min(1.0, joy_x))
            steer_angle = STEER_CENTER_DEG + steer_norm * STEER_RANGE_DEG
            steer_angle = max(STEER_CENTER_DEG - STEER_RANGE_DEG,
                              min(STEER_CENTER_DEG + STEER_RANGE_DEG, steer_angle))
            max_steer_step = STEER_RAMP_DEG_PER_SEC * loop_dt_s
            applied_steer += max(-max_steer_step, min(max_steer_step, steer_angle - applied_steer))
            servo_three.set_angle(applied_steer)

            if abs(applied_throttle) >= JOYSTICK_DEADBAND or abs(applied_steer - STEER_CENTER_DEG) > 1.0:
                note_driving()
        else:
            # stop_motors() re-centers the servo whenever control is lost
            applied_steer = STEER_CENTER_DEG

        # ---- Sensor packets ----
        # The encoders and the IMU are read on their own schedules, and each new
        # reading goes out straight away in its own packet (format at the top of
        # the file), so the laptop can apply each correction as it arrives
        # At most one sensor packet per pass, so the two never go out back to
        # back: if the encoders send this pass, the IMU waits for the next one
        outgoing = []
        try:
            if time.ticks_diff(now, last_enc_read) >= enc_interval_ms:
                last_enc_read = now
                total_l = motor_three.get_position() * ENCODER_PERCENT_OFFSET
                total_r = motor_four.get_position() * ENCODER_PERCENT_OFFSET
                recalibrate_gyro_if_still(total_l, total_r, abs(applied_throttle) >= JOYSTICK_DEADBAND)
                if (total_l, total_r) != last_enc_sent or \
                        time.ticks_diff(now, last_enc_send) >= SENSOR_HEARTBEAT_MS:
                    enc_seq += 1
                    outgoing.append("ENC,{},{},{:.6f},{:.6f},{:.3f},{:.2f}".format(
                        enc_seq, now, total_l, total_r, applied_throttle, applied_steer))
                    last_enc_sent = (total_l, total_r)
                    last_enc_send = now

            if not outgoing and time.ticks_diff(now, last_imu_read) >= imu_interval_ms:
                last_imu_read = now
                heading = imu_heading_rad()
                if last_imu_sent is None or \
                        abs(wrap_pi(heading - last_imu_sent)) >= IMU_MIN_CHANGE_RAD or \
                        time.ticks_diff(now, last_imu_send) >= SENSOR_HEARTBEAT_MS:
                    imu_seq += 1
                    outgoing.append("IMU,{},{},{:.6f}".format(imu_seq, now, heading))
                    last_imu_sent = heading
                    last_imu_send = now
        except Exception as e:
            # a sensor read failing (e.g. an I2C error) isn't a WiFi problem
            log_error("SENSOR", "{}: {}".format(type(e).__name__, e))

        if outgoing:
            # Straight to the laptop while it's driving us, otherwise broadcast
            target = (controller_ip, SENSOR_PORT) if gamepad_active and controller_ip else dest
            for msg in outgoing:
                try:
                    sock_send.sendto(msg.encode(), target)
                    send_count += 1
                    consecutive_send_errors = 0
                except OSError as e:
                    error_count += 1
                    consecutive_send_errors += 1
                    if consecutive_send_errors <= 3:
                        log_error("SEND", "OSError #{}: {} (errno={}) wlan.isconnected={}".format(
                            error_count, e, getattr(e, 'errno', '?'), wlan.isconnected()))
                    elif consecutive_send_errors == 4:
                        log_error("SEND", "(suppressing further errors)")
                except Exception as e:
                    error_count += 1
                    log_error("SEND", "{}: {}".format(type(e).__name__, e))

        flush_log_if_due()
        feed_watchdog()
        time.sleep_ms(LOOP_SLEEP_MS)


# ============================================================
# Top-level guard
# ============================================================
try:
    main()
except KeyboardInterrupt:
    log_info("EXIT", "KeyboardInterrupt")
    stop_motors()
except Exception as e:
    log_error("CRASH", "Uncaught: {}: {}".format(type(e).__name__, e))
    try:
        import io
        s = io.StringIO()
        sys.print_exception(e, s)
        log_error("CRASH", "tb:\n" + s.getvalue())
    except Exception:
        pass
    stop_motors()
finally:
    try:
        flush_log()
        if _log_file is not None:
            _log_file.write("=== shutdown ===\n")
            _log_file.flush()
            _log_file.close()
    except Exception:
        pass
