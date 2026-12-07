"""
wheel_bridge.py

Lets the game use a steering wheel on macOS: a Thrustmaster TMX or a Logitech G29.

  * Thrustmaster TMX: speaks Xbox One's GIP protocol over USB instead of
    standard HID, so macOS (and Godot) can't see it as a controller. Nothing
    else claims it either, so this script talks to it directly with libusb:
    it sends the GIP "power on" message, which starts the wheel's input reports.
  * Logitech G29 (with its switch on PC, or PS3 on older wheels): a standard HID device, which macOS
    claims, so it's read through hidapi instead. Godot on macOS only sees the
    game controllers Apple supports, not wheels, so the G29 needs this too.
    The G29 has no centring spring of its own, so it's told to self-centre.

Either way it reads steering, pedals and buttons and sends them to the game on
UDP 127.0.0.1:6004 as
         WHEEL,<steer>,<gas>,<brake>,<buttons>
steer -1 (full left) .. 1 (full right), gas/brake 0 (up) .. 1 (floored),
buttons = the TMX's GIP button bits (see TMX_BUTTONS below; the G29's buttons
are translated to the TMX's, so the game treats both wheels the same)

Packets are sent on every change and at least every HEARTBEAT_S, so the game
knows the wheel is still there when nobody is touching it. Unplugging and
replugging the wheel is handled: it keeps looking for one.

Started by NetworkReceiver.gd with the same Python as fusion (needs
`pip install pyusb libusb-package hidapi`). To test on its own:
    python Scripts/wheel_bridge.py
To see a wheel's raw reports (for checking its byte layout):
    python Scripts/wheel_bridge.py --dump
"""

import os
import socket
import sys
import time

import usb.core
import usb.util
import libusb_package

try:
    import hid   # hidapi, for the G29
except ImportError:
    hid = None

GAME_ADDR = ("127.0.0.1", 6004)
HEARTBEAT_S = 0.05
RETRY_S = 1.0

DUMP = "--dump" in sys.argv

# Everything this prints also goes here (next to fusion.log), since the game starts
# it without showing its output. Every STATUS_EVERY_S it notes how many readings
# the wheel sent and the latest values, so "connected but nothing moves" shows up
LOG_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "wheel_bridge.log")
# Earlier runs are kept (until it's LOG_MAX_BYTES), so restarting the game after a
# problem doesn't erase what happened
STATUS_EVERY_S = 5.0
LOG_MAX_BYTES = 1000000
try:
    _keep = os.path.exists(LOG_PATH) and os.path.getsize(LOG_PATH) < LOG_MAX_BYTES
    _log_file = open(LOG_PATH, "a" if _keep else "w")
except OSError:
    _log_file = None

# ---------------- Thrustmaster TMX (libusb) ----------------

# USB IDs of the TMX (Thrustmaster vendor 0x044f)
TMX_IDS = [(0x044F, 0xB67E)]

EP_OUT = 0x01
EP_IN = 0x81

GIP_INPUT = 0x20
GIP_POWER_ON = bytes([0x05, 0x20, 0x00, 0x01, 0x00])

# Byte layout of the TMX's input report (measured from this wheel):
#   [4]    buttons: A 0x10, B 0x20, X 0x40, Y 0x80, menu 0x04, view 0x08
#   [5]    buttons: paddles 0x10 / 0x20, d-pad 0x01-0x08
#   [6:8]  steering, 0 (full left) .. 65535 (full right), little-endian
#   [8:10] gas pedal, 0 .. 1023
#   [10:12] brake pedal, 0 .. 1023
TMX_PEDAL_MAX = 1023.0

# The button bits sent to the game (the TMX's own: data[4] | data[5] << 8)
TMX_BUTTONS = {
    "A": 0x0010, "B": 0x0020, "X": 0x0040, "Y": 0x0080,
    "menu": 0x0004, "view": 0x0008,
    "right_paddle": 0x1000, "left_paddle": 0x2000,
    "up": 0x0100, "down": 0x0200, "left": 0x0400, "right": 0x0800,
    "horn": 0x10000,  # G29 only (above the TMX's 16 bits)
}

# ---------------- Logitech G29 (hidapi) ----------------

LOGITECH_VID = 0x046D
# The G29 with its switch on PC (PS3 on older wheels): Logitech's own protocol.
# Other Logitech devices named like a G29 are tried too, in case a revision uses
# another ID in that mode. On PS4 it sends a PlayStation-style report this doesn't read
G29_PIDS = [0xC24F]
G29_NAMES = ["G29", "Driving Force"]
G29_PS4_PIDS = [0xC260]

# Byte layout of the G29's input report in PC / PS3 mode (check with --dump):
#   [0]    d-pad in the low 4 bits (0 up, 2 right, 4 down, 6 left, 8 none);
#          cross 0x10, square 0x20, circle 0x40, triangle 0x80
#   [1]    right paddle 0x01, left paddle 0x02, R2 0x04, L2 0x08,
#          share 0x10, options 0x20, R3 0x40, L3 0x80
#   [3]    PS button 0x10
#   [4:6]  steering, 0 (full left) .. 65535 (full right), little-endian
#   [6]    gas pedal, 255 (up) .. 0 (floored)
#   [7]    brake pedal, 255 (up) .. 0 (floored)
#   [8]    clutch pedal, 255 (up) .. 0 (floored): a second brake (the kart has no gears)
G29_REPORT_LEN = 12

# G29 buttons -> the TMX bits the game knows (the right paddle uses items, as on the TMX).
# The G29 has no horn, so the PS button in the middle of the wheel is used as one
G29_TO_TMX = [
    (0, 0x10, "A"), (0, 0x40, "B"), (0, 0x20, "X"), (0, 0x80, "Y"),
    (1, 0x01, "right_paddle"), (1, 0x02, "left_paddle"),
    (1, 0x20, "menu"), (1, 0x10, "view"),
    (3, 0x10, "horn"),
]
G29_HAT = {0: "up", 2: "right", 4: "down", 6: "left"}

# Logitech's classic force feedback commands (as the Linux driver sends them):
# switch off the default spring, then turn on auto-centring at a medium strength
G29_AUTOCENTER_OFF = bytes([0xF5, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
G29_AUTOCENTER_SET = bytes([0xFE, 0x0D, 0x03, 0x03, 0x60, 0x00, 0x00])
G29_AUTOCENTER_ON = bytes([0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])

# Sometimes the G29 connects but never sends a reading until it's unplugged and
# plugged back in. An untouched wheel is silent too, so it's first just opened again
# every G29_REOPEN_S until it sends something; after G29_RESET_S, once, its USB
# connection is reset, which is like replugging it (it may turn to find its centre)
G29_REOPEN_S = 3.0
G29_RESET_S = 8.0


def log(msg):
    line = "[wheel_bridge] " + msg
    print(line, flush=True)
    if _log_file is not None:
        _log_file.write(time.strftime("%m-%d %H:%M:%S ") + line + "\n")
        _log_file.flush()


class Status:
    """Counts the wheel's readings and logs them every STATUS_EVERY_S"""
    def __init__(self, name):
        self.name = name
        self.reports = 0
        self.ever = False    # any reading since it connected?
        self.last = time.monotonic()

    def update(self, got_report, state):
        if got_report:
            self.reports += 1
            self.ever = True
        now = time.monotonic()
        if now - self.last >= STATUS_EVERY_S:
            # (a wheel only sends readings when something on it moves)
            if self.reports:
                note = ""
            elif self.ever:
                note = " (not being touched, or it stopped sending)"
            else:
                note = (" (none since it connected: if it's being turned, replug it, or on macOS give the app "
                        "that started this Input Monitoring permission)")
            log("{}: {} readings in {:.0f} s{} | steer {:+.2f} gas {:.2f} brake {:.2f} buttons {:#06x}".format(
                self.name, self.reports, now - self.last, note, *state))
            self.reports = 0
            self.last = now


def send(sock, state):
    sock.sendto("WHEEL,{:.4f},{:.4f},{:.4f},{}".format(*state).encode(), GAME_ADDR)


def dump(name, data):
    print("[{}] {}".format(name, " ".join("{:02x}".format(b) for b in data)), flush=True)


# ---------------- TMX ----------------

def find_tmx(backend):
    for vid, pid in TMX_IDS:
        dev = usb.core.find(idVendor=vid, idProduct=pid, backend=backend)
        if dev is not None:
            return dev
    return None


def parse_tmx(data):
    """Returns (steer, gas, brake, buttons) from a GIP input report, or None."""
    if len(data) < 12 or data[0] != GIP_INPUT:
        return None
    raw_steer = data[6] | (data[7] << 8)
    steer = max(-1.0, min(1.0, (raw_steer - 32768) / 32767.0))
    gas = (data[8] | (data[9] << 8)) / TMX_PEDAL_MAX
    brake = (data[10] | (data[11] << 8)) / TMX_PEDAL_MAX
    buttons = data[4] | (data[5] << 8)
    return steer, min(gas, 1.0), min(brake, 1.0), buttons


def run_tmx(backend, sock):
    dev = find_tmx(backend)
    if dev is None:
        return False
    try:
        dev.set_configuration(1)
    except usb.core.USBError:
        pass   # already configured
    usb.util.claim_interface(dev, 0)
    dev.write(EP_OUT, GIP_POWER_ON, timeout=500)
    log("Thrustmaster TMX connected")
    # An already-started wheel only reports when something changes, so start
    # from centred with the pedals up; the first touch sends the real values
    # (every report carries all of them)
    state = (0.0, 0.0, 0.0, 0)
    last_sent = 0.0
    status = Status("TMX")
    try:
        while True:
            changed = False
            try:
                data = bytes(dev.read(EP_IN, 64, timeout=int(HEARTBEAT_S * 1000)))
                if DUMP:
                    dump("TMX", data)
                parsed = parse_tmx(data)
                if parsed is not None:
                    state = parsed
                    changed = True
            except usb.core.USBTimeoutError:
                pass
            status.update(changed, state)
            now = time.monotonic()
            if changed or now - last_sent >= HEARTBEAT_S:
                send(sock, state)
                last_sent = now
    except usb.core.USBError as e:
        log("TMX lost ({}), waiting for a wheel".format(e))
    finally:
        try:
            usb.util.release_interface(dev, 0)
            usb.util.dispose_resources(dev)
        except Exception:
            pass
    return True


# ---------------- G29 ----------------

_warned_ps4 = False
# When the G29 was first opened without having sent anything since (None: it has),
# and whether its USB connection has been reset for that
_g29_silent_since = None
_g29_was_reset = False

def find_g29():
    global _warned_ps4
    if hid is None:
        return None
    devices = hid.enumerate(LOGITECH_VID, 0)
    for info in devices:
        if info["product_id"] in G29_PIDS:
            return info
    for info in devices:
        name = info.get("product_string") or ""
        if info["product_id"] not in G29_PS4_PIDS and any(n in name for n in G29_NAMES):
            return info
    if not _warned_ps4 and any(info["product_id"] in G29_PS4_PIDS for info in devices):
        log("a G29 is plugged in with its switch on PS4: move it to PC (or PS3)")
        _warned_ps4 = True
    return None


def parse_g29(data):
    """Returns (steer, gas, brake, buttons) from a G29 (PC / PS3 mode) report, or None."""
    if len(data) < 9:
        return None
    raw_steer = data[4] | (data[5] << 8)
    steer = max(-1.0, min(1.0, (raw_steer - 32768) / 32767.0))
    # the pedals count down as they're pressed. The clutch brakes too (the kart has
    # no gears), so the brake sent is whichever of the two is pressed harder
    gas = (255 - data[6]) / 255.0
    brake = max(255 - data[7], 255 - data[8]) / 255.0
    buttons = 0
    for byte, bit, name in G29_TO_TMX:
        if data[byte] & bit:
            buttons |= TMX_BUTTONS[name]
    hat = G29_HAT.get(data[0] & 0x0F)
    if hat is not None:
        buttons |= TMX_BUTTONS[hat]
    return steer, gas, brake, buttons


def g29_autocenter(dev):
    """The G29 has no spring, so without this it doesn't come back to centre"""
    for command in (G29_AUTOCENTER_OFF, G29_AUTOCENTER_SET, G29_AUTOCENTER_ON):
        try:
            dev.write(b"\x00" + command)   # report ID 0, then the command
        except (OSError, ValueError) as e:
            log("couldn't set the G29's centring ({})".format(e))
            return


def reset_g29(backend, info):
    """Resets the wheel's USB connection, like unplugging it and plugging it back in."""
    dev = None
    try:
        dev = usb.core.find(idVendor=info["vendor_id"], idProduct=info["product_id"], backend=backend)
        if dev is None:
            log("couldn't reset the G29: libusb doesn't see it. Unplug it and plug it back in")
            return
        dev.reset()
        log("G29 reset")
    except (usb.core.USBError, NotImplementedError, ValueError) as e:
        log("couldn't reset the G29 ({}). Unplug it and plug it back in".format(e))
    finally:
        if dev is not None:
            usb.util.dispose_resources(dev)


def run_g29(sock, backend=None):
    global _g29_silent_since, _g29_was_reset
    info = find_g29()
    if info is None:
        _g29_silent_since = None    # unplugged: start over
        return False
    dev = hid.device()
    dev.open_path(info["path"])
    dev.set_nonblocking(False)
    log("Logitech G29 connected: {} ({:04x}:{:04x})".format(
        info.get("product_string") or "?", info["vendor_id"], info["product_id"]))
    g29_autocenter(dev)
    state = (0.0, 0.0, 0.0, 0)
    last_sent = 0.0
    status = Status("G29")
    opened = time.monotonic()
    if _g29_silent_since is None:
        _g29_silent_since = opened
    reset = False
    try:
        while True:
            changed = False
            data = dev.read(64, int(HEARTBEAT_S * 1000))
            if data:
                if DUMP:
                    dump("G29", data)
                parsed = parse_g29(data)
                if parsed is not None and parsed != state:
                    state = parsed
                    changed = True
                _g29_silent_since = None
                _g29_was_reset = False
            status.update(bool(data), state)
            now = time.monotonic()
            if changed or now - last_sent >= HEARTBEAT_S:
                send(sock, state)
                last_sent = now
            if not status.ever:
                if backend is not None and not _g29_was_reset and now - _g29_silent_since >= G29_RESET_S:
                    log("nothing from the G29 for {:.0f} s, resetting it".format(now - _g29_silent_since))
                    _g29_was_reset = reset = True
                    break
                if now - opened >= G29_REOPEN_S:
                    log("nothing from the G29 yet, opening it again")
                    break
    except (OSError, ValueError) as e:
        log("G29 lost ({}), waiting for a wheel".format(e))
    finally:
        try:
            dev.close()
        except Exception:
            pass
    if reset:
        reset_g29(backend, info)
    return True


def main():
    backend = libusb_package.get_libusb1_backend()
    if backend is None:
        log("libusb not found (pip install libusb-package); the TMX won't work")
    if hid is None:
        log("hidapi not found (pip install hidapi); the G29 won't work")
    if backend is None and hid is None:
        sys.exit(1)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    log("looking for a wheel (Thrustmaster TMX or Logitech G29)")
    while True:
        found = False
        try:
            if backend is not None:
                found = run_tmx(backend, sock)
        except usb.core.USBError as e:
            log("could not open the TMX: {}".format(e))
        try:
            if not found:
                found = run_g29(sock, backend)
        except (OSError, ValueError) as e:
            log("could not open the G29: {}".format(e))
        if not found:
            time.sleep(RETRY_S)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
