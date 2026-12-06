# """
# wheel_bridge.py

# Lets the game use a Thrustmaster TMX wheel on macOS, which has no driver for it.

# The TMX speaks Xbox One's GIP protocol over USB instead of standard HID, so
# macOS (and Godot) can't see it as a controller. Nothing else claims it either,
# so this script talks to it directly with libusb:
#   1. sends the GIP "power on" message, which starts the wheel's input reports
#   2. reads steering, pedals and buttons
#   3. sends them to the game on UDP 127.0.0.1:6004 as
#          WHEEL,<steer>,<gas>,<brake>,<buttons>
#      steer -1 (full left) .. 1 (full right), gas/brake 0 (up) .. 1 (floored),
#      buttons = GIP button bits (see BUTTON_* below)

# Packets are sent on every change and at least every HEARTBEAT_S, so the game
# knows the wheel is still there when nobody is touching it. Unplugging and
# replugging the wheel is handled: it keeps looking for it.

# Started by NetworkReceiver.gd with the same Python as fusion (needs
# `pip install pyusb libusb-package`). To test on its own:
#     python Scripts/wheel_bridge.py
# """

# import socket
# import sys
# import time

# import usb.core
# import usb.util
# import libusb_package

# # USB IDs of the TMX (Thrustmaster vendor 0x044f)
# # WHEELS = [(0x044F, 0xB67E)]
# WHEELS = [
#     (0x044F, 0xB67E),   # Thrustmaster TMX
#     (0x046D, 0xC24F),   # Logitech G29 (native mode)
#     (0x046D, 0xC294),   # Logitech G29 in compatibility mode ("Driving Force")
# ]

# GAME_ADDR = ("127.0.0.1", 6004)
# HEARTBEAT_S = 0.05
# RETRY_S = 1.0

# EP_OUT = 0x01
# EP_IN = 0x81

# GIP_INPUT = 0x20
# GIP_POWER_ON = bytes([0x05, 0x20, 0x00, 0x01, 0x00])

# # Byte layout of the TMX's input report (measured from this wheel):
# #   [4]    buttons: A 0x10, B 0x20, X 0x40, Y 0x80, menu 0x04, view 0x08
# #   [5]    buttons: paddles 0x10 / 0x20, d-pad 0x01-0x08
# #   [6:8]  steering, 0 (full left) .. 65535 (full right), little-endian
# #   [8:10] gas pedal, 0 .. 1023
# #   [10:12] brake pedal, 0 .. 1023
# PEDAL_MAX = 1023.0


# def log(msg):
#     print("[wheel_bridge] " + msg, flush=True)


# def find_wheel(backend):
#     for vid, pid in WHEELS:
#         dev = usb.core.find(idVendor=vid, idProduct=pid, backend=backend)
#         if dev is not None:
#             return dev
#     return None


# def open_wheel(dev):
#     try:
#         dev.set_configuration(1)
#     except usb.core.USBError:
#         pass   # already configured
#     usb.util.claim_interface(dev, 0)
#     dev.write(EP_OUT, GIP_POWER_ON, timeout=500)


# def parse_input(data):
#     """Returns (steer, gas, brake, buttons) from a GIP input report, or None."""
#     if len(data) < 12 or data[0] != GIP_INPUT:
#         return None
#     raw_steer = data[6] | (data[7] << 8)
#     steer = max(-1.0, min(1.0, (raw_steer - 32768) / 32767.0))
#     gas = (data[8] | (data[9] << 8)) / PEDAL_MAX
#     brake = (data[10] | (data[11] << 8)) / PEDAL_MAX
#     buttons = data[4] | (data[5] << 8)
#     return steer, min(gas, 1.0), min(brake, 1.0), buttons


# def run(backend, sock):
#     dev = find_wheel(backend)
#     if dev is None:
#         return False
#     open_wheel(dev)
#     log("wheel connected")
#     # An already-started wheel only reports when something changes, so start
#     # from centred with the pedals up; the first touch sends the real values
#     # (every report carries all of them)
#     state = (0.0, 0.0, 0.0, 0)
#     last_sent = 0.0
#     try:
#         while True:
#             changed = False
#             try:
#                 data = bytes(dev.read(EP_IN, 64, timeout=int(HEARTBEAT_S * 1000)))
#                 parsed = parse_input(data)
#                 if parsed is not None:
#                     state = parsed
#                     changed = True
#             except usb.core.USBTimeoutError:
#                 pass
#             now = time.monotonic()
#             if changed or now - last_sent >= HEARTBEAT_S:
#                 sock.sendto("WHEEL,{:.4f},{:.4f},{:.4f},{}".format(*state).encode(), GAME_ADDR)
#                 last_sent = now
#     except usb.core.USBError as e:
#         log("wheel lost ({}), waiting for it".format(e))
#     finally:
#         try:
#             usb.util.release_interface(dev, 0)
#             usb.util.dispose_resources(dev)
#         except Exception:
#             pass
#     return True


# def main():
#     backend = libusb_package.get_libusb1_backend()
#     if backend is None:
#         log("libusb not found (pip install libusb-package)")
#         sys.exit(1)
#     sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
#     log("looking for the wheel")
#     while True:
#         try:
#             if not run(backend, sock):
#                 time.sleep(RETRY_S)
#         except usb.core.USBError as e:
#             log("could not open the wheel: {}".format(e))
#             time.sleep(RETRY_S)


# if __name__ == "__main__":
#     try:
#         main()
#     except KeyboardInterrupt:
#         pass


"""
wheel_bridge.py

Lets the game use a racing wheel on macOS: a Thrustmaster TMX or a Logitech G29.
Either way it sends the game, on UDP 127.0.0.1:6004:
         WHEEL,<steer>,<gas>,<brake>,<buttons>
     steer -1 (full left) .. 1 (full right), gas/brake 0 (up) .. 1 (floored),
     buttons = GIP (Xbox) button bits, the same for both wheels (see BUTTON_* below)

Thrustmaster TMX: speaks Xbox One's GIP protocol over USB instead of standard
HID, so macOS (and Godot) can't see it as a controller and nothing else claims
it. This talks to it directly with libusb:
  1. sends the GIP "power on" message, which starts the wheel's input reports
  2. reads steering, pedals and buttons

Logitech G29: a standard HID device, which macOS's own HID driver claims, so
libusb can't take it over; it's read through HID (hidapi) instead. It can start
in a compatibility mode (USB ID 046d:c294, a "Driving Force" wheel with less
steering range and a different report); this switches it to its native G29 mode
(046d:c24f) first, as Logitech's software and Linux do. The switch on the wheel
must be on PS3 (on PS4 it doesn't work as a computer wheel).

Packets are sent on every change and at least every HEARTBEAT_S, so the game
knows the wheel is still there when nobody is touching it. Unplugging and
replugging the wheel is handled: it keeps looking for it.

Started by NetworkReceiver.gd with the same Python as fusion. Needs
    pip install pyusb libusb-package     (TMX)
    pip install hidapi                   (G29)
(either set alone is fine if you only have that wheel). To test on its own:
    python Scripts/wheel_bridge.py
    python Scripts/wheel_bridge.py --raw     # print the G29's raw reports (to check the layout)
"""

import socket
import sys
import time

try:
    import usb.core
    import usb.util
    import libusb_package
except ImportError:
    usb = None

try:
    import hid      # pip install hidapi
except ImportError:
    hid = None

GAME_ADDR = ("127.0.0.1", 6004)
HEARTBEAT_S = 0.05
RETRY_S = 1.0

# Buttons, as the game receives them (GIP bits, the TMX's own layout)
BUTTON_MENU = 0x0004
BUTTON_VIEW = 0x0008
BUTTON_A = 0x0010
BUTTON_B = 0x0020
BUTTON_X = 0x0040
BUTTON_Y = 0x0080
BUTTON_DPAD_UP = 0x0100
BUTTON_DPAD_DOWN = 0x0200
BUTTON_DPAD_LEFT = 0x0400
BUTTON_DPAD_RIGHT = 0x0800
BUTTON_PADDLE_LEFT = 0x1000
BUTTON_PADDLE_RIGHT = 0x2000


def log(msg):
    print("[wheel_bridge] " + msg, flush=True)


# ================================================================ Thrustmaster TMX (libusb, GIP)
TMX = (0x044F, 0xB67E)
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
PEDAL_MAX = 1023.0


def tmx_parse(data):
    """Returns (steer, gas, brake, buttons) from a GIP input report, or None."""
    if len(data) < 12 or data[0] != GIP_INPUT:
        return None
    raw_steer = data[6] | (data[7] << 8)
    steer = max(-1.0, min(1.0, (raw_steer - 32768) / 32767.0))
    gas = (data[8] | (data[9] << 8)) / PEDAL_MAX
    brake = (data[10] | (data[11] << 8)) / PEDAL_MAX
    buttons = data[4] | (data[5] << 8)
    return steer, min(gas, 1.0), min(brake, 1.0), buttons


def tmx_run(backend, sock):
    """Drives the TMX until it's unplugged. False if it isn't there."""
    dev = usb.core.find(idVendor=TMX[0], idProduct=TMX[1], backend=backend)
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
    try:
        while True:
            changed = False
            try:
                data = bytes(dev.read(EP_IN, 64, timeout=int(HEARTBEAT_S * 1000)))
                parsed = tmx_parse(data)
                if parsed is not None:
                    state = parsed
                    changed = True
            except usb.core.USBTimeoutError:
                pass
            last_sent = send(sock, state, changed, last_sent)
    except usb.core.USBError as e:
        log("TMX lost ({}), waiting for a wheel".format(e))
    finally:
        try:
            usb.util.release_interface(dev, 0)
            usb.util.dispose_resources(dev)
        except Exception:
            pass
    return True


# ================================================================ Logitech G29 (HID)
LOGITECH = 0x046D
G29_NATIVE = 0xC24F
G29_COMPAT = 0xC294     # how it starts until switched ("Driving Force" compatibility mode)

# Switch to native G29 mode (from Linux's hid-lg4ff): don't fall back to
# compatibility mode on a USB reset, then switch. The wheel then reconnects as 046d:c24f
G29_MODE_SWITCH = [bytes([0xF8, 0x0A, 0x00, 0x00, 0x00, 0x00, 0x00]),
                   bytes([0xF8, 0x09, 0x05, 0x01, 0x01, 0x00, 0x00])]

# Byte layout of the G29's native input report (from public descriptions of the
# wheel; check it with --raw and adjust here if a value comes out wrong):
#   [0] low 4 bits: d-pad (0 up, 1 up-right, 2 right ... 7 up-left, 8 released)
#   [0] high 4 bits: buttons  square 0x10, cross 0x20, circle 0x40, triangle 0x80
#   [1] buttons: right paddle 0x01, left paddle 0x02, R2 0x04, L2 0x08,
#                share 0x10, options 0x20, R3 0x40, L3 0x80
#   [4:6] steering, 0 (full left) .. 65535 (full right), little-endian
#   [6] gas, [7] brake, [8] clutch: 255 = up, 0 = floored
G29_STEER_LO, G29_STEER_HI = 4, 5
G29_GAS, G29_BRAKE = 6, 7
G29_MIN_LEN = 9
# G29 button -> game button: (report byte, bit, game button)
G29_BUTTONS = [
    (0, 0x20, BUTTON_A),             # cross
    (0, 0x40, BUTTON_B),             # circle
    (0, 0x10, BUTTON_X),             # square
    (0, 0x80, BUTTON_Y),             # triangle
    (1, 0x20, BUTTON_MENU),          # options
    (1, 0x10, BUTTON_VIEW),          # share
    (1, 0x02, BUTTON_PADDLE_LEFT),   # left paddle
    (1, 0x01, BUTTON_PADDLE_RIGHT),  # right paddle
]
G29_DPAD = {0: BUTTON_DPAD_UP, 1: BUTTON_DPAD_UP | BUTTON_DPAD_RIGHT, 2: BUTTON_DPAD_RIGHT,
            3: BUTTON_DPAD_DOWN | BUTTON_DPAD_RIGHT, 4: BUTTON_DPAD_DOWN,
            5: BUTTON_DPAD_DOWN | BUTTON_DPAD_LEFT, 6: BUTTON_DPAD_LEFT, 7: BUTTON_DPAD_UP | BUTTON_DPAD_LEFT}


def g29_parse(data):
    """Returns (steer, gas, brake, buttons) from a G29 native report, or None."""
    if len(data) < G29_MIN_LEN:
        return None
    raw_steer = data[G29_STEER_LO] | (data[G29_STEER_HI] << 8)
    steer = max(-1.0, min(1.0, (raw_steer - 32768) / 32767.0))
    gas = (255 - data[G29_GAS]) / 255.0
    brake = (255 - data[G29_BRAKE]) / 255.0
    buttons = G29_DPAD.get(data[0] & 0x0F, 0)
    for byte, bit, game_bit in G29_BUTTONS:
        if data[byte] & bit:
            buttons |= game_bit
    return steer, gas, brake, buttons


def g29_find():
    """-> (path, product id) of a connected G29, or (None, None)."""
    for pid in (G29_NATIVE, G29_COMPAT):
        for info in hid.enumerate(LOGITECH, pid):
            return info["path"], pid
    return None, None


def g29_switch_mode(path):
    """Asks a G29 in compatibility mode to reconnect in native mode."""
    dev = hid.device()
    dev.open_path(path)
    try:
        for cmd in G29_MODE_SWITCH:
            dev.write(b"\x00" + cmd)     # report ID 0, then the command
            time.sleep(0.05)
    finally:
        dev.close()


def g29_run(sock, raw=False):
    """Drives the G29 until it's unplugged. False if it isn't there."""
    path, pid = g29_find()
    if path is None:
        return False
    if pid == G29_COMPAT:
        log("Logitech G29 found in compatibility mode: switching it to native mode")
        try:
            g29_switch_mode(path)
        except (OSError, IOError) as e:
            log("couldn't switch it ({}); is the switch on the wheel on PS3?".format(e))
            time.sleep(RETRY_S)
            return True
        # it disconnects and comes back as the native wheel
        for _ in range(30):
            time.sleep(0.2)
            path, pid = g29_find()
            if pid == G29_NATIVE:
                break
        else:
            log("it didn't come back in native mode; is the switch on the wheel on PS3?")
            return True
    dev = hid.device()
    try:
        dev.open_path(path)
    except (OSError, IOError) as e:
        log("couldn't open the G29 ({}). On macOS, check System Settings > Privacy & Security > "
            "Input Monitoring for the app running this".format(e))
        time.sleep(RETRY_S)
        return True
    log("Logitech G29 connected" + (" (printing raw reports)" if raw else ""))
    state = (0.0, 0.0, 0.0, 0)
    last_sent, last_raw = 0.0, None
    try:
        while True:
            changed = False
            data = dev.read(64, int(HEARTBEAT_S * 1000))
            if data:
                if raw and data != last_raw:
                    print_raw(data, last_raw)
                    last_raw = list(data)
                parsed = g29_parse(data)
                if parsed is not None and parsed != state:
                    state = parsed
                    changed = True
            last_sent = send(sock, state, changed, last_sent)
    except (OSError, IOError) as e:
        log("G29 lost ({}), waiting for a wheel".format(e))
    finally:
        try:
            dev.close()
        except Exception:
            pass
    return True


def print_raw(data, prev):
    """One line per report, bytes that changed in [brackets], with the parsed values."""
    cells = []
    for i, b in enumerate(data[:16]):
        s = "{:3d}".format(b)
        cells.append("[" + s + "]" if prev is not None and i < len(prev) and prev[i] != b else " " + s + " ")
    p = g29_parse(data)
    extra = "  -> steer {:+.3f} gas {:.2f} brake {:.2f} buttons 0x{:04x}".format(*p) if p else ""
    print("".join(cells) + extra, flush=True)


# ================================================================ common
def send(sock, state, changed, last_sent):
    now = time.monotonic()
    if changed or now - last_sent >= HEARTBEAT_S:
        sock.sendto("WHEEL,{:.4f},{:.4f},{:.4f},{}".format(*state).encode(), GAME_ADDR)
        return now
    return last_sent


def main():
    raw = "--raw" in sys.argv[1:]
    backend = None
    if usb is not None:
        backend = libusb_package.get_libusb1_backend()
    if backend is None and hid is None:
        log("neither libusb (pip install pyusb libusb-package, for the TMX) nor hidapi "
            "(pip install hidapi, for the G29) is installed")
        sys.exit(1)
    if backend is None:
        log("libusb not installed: only the Logitech G29 will be found (pip install pyusb libusb-package for the TMX)")
    if hid is None:
        log("hidapi not installed: only the Thrustmaster TMX will be found (pip install hidapi for the G29)")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    log("looking for a wheel")
    while True:
        found = False
        if backend is not None:
            try:
                found = tmx_run(backend, sock)
            except usb.core.USBError as e:
                log("could not open the TMX: {}".format(e))
        if not found and hid is not None:
            try:
                found = g29_run(sock, raw)
            except (OSError, IOError) as e:
                log("could not open the G29: {}".format(e))
        if not found:
            time.sleep(RETRY_S)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass