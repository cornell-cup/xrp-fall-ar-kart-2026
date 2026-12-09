# AR Kart Racing

This repository contains the code for AR Kart Racing: the interactive racing game integrated with an XRP robot kart attached to a camera for an immersive AR experience!

# Contributors

## Cornell Cup Robotics
- Rishi Yennu
- Lalo Esparza
- Hyelharra Banu
- Sandhya Augustine

## RIT (Initial Development)
- Camille Lach
- Max Horton
- Jamie Zheng

# Technical
- Engine: Godot
- Languages: C#, GDScript, Python

# How to Set Up

## Godot
Install **Godot 4.4.1 .NET** (the C# build, not the standard one) and the **.NET 8 SDK**. Open
`xrpfall2025/project.godot`, then press **Build** (the hammer, top right) once so the C# scripts compile.

## Python Environment (if you don't already have one):
```bash
conda create -n ar-kart python=3.11 -y
conda activate ar-kart
```
Python 3.11 to 3.13 all work.

## Install Packages
```bash
pip install numpy opencv-python-headless pupil-apriltags pyinstaller pyusb libusb-package hidapi
python -c "import cv2, numpy, pupil_apriltags, PyInstaller, usb, libusb_package, hid; print('OK')"
```
`pyusb`, `libusb-package` and `hidapi` are for the steering wheels. macOS can't use a Thrustmaster TMX or a Logitech G29 as a game controller, so the game runs `Scripts/wheel_bridge.py` to read them (TMX over USB, G29 through hidapi; put the G29's switch on **PC**, or **PS3** on older wheels). Check a wheel's raw readings with `python Scripts/wheel_bridge.py --dump`.

When you run the game from the Godot editor, it starts `Scripts/laptop_fusion.py` (the camera and
localization) with the `ar-kart` conda Python automatically. If it can't find that Python (the Godot
output says "No ar-kart Python found"), set `FUSION_PYTHON` near the top of
`Scripts/NetworkReceiver.gd` to the output of `conda activate ar-kart && which python`.

## Building fusion for an exported game

Only needed for an exported game (or a machine without the conda environment); the editor runs the
Python script directly.

macOS / Linux:
```bash
cd xrpfall2025/Scripts
pyinstaller --onedir --clean --noconfirm --collect-all pupil_apriltags --name laptop_fusion laptop_fusion.py
cd ..
rm -rf fusion
mv Scripts/dist/laptop_fusion fusion
touch fusion/.gdignore
```

Windows (PowerShell):
```powershell
cd xrpfall2025\Scripts
pyinstaller --onedir --clean --noconfirm --collect-all pupil_apriltags --name laptop_fusion laptop_fusion.py
cd ..
Remove-Item -Recurse -Force fusion -ErrorAction SilentlyContinue
Move-Item Scripts\dist\laptop_fusion fusion
New-Item fusion\.gdignore -ItemType File
```

Rebuild it whenever `laptop_fusion.py` or `fusion_core.py` changes. The game and fusion have to
agree on the video format, so an old build shows no camera picture.

`fusion/.gdignore` stops the Godot editor from trying to import the hundreds of library files
inside the folder. The first launch after a rebuild can take ~30 s on macOS while it checks the
new files; after that it starts in about a second. An exported game uses `fusion/` first and falls
back to the Python script if it's missing; the editor does it the other way round.

## The kart

- **XRP:** upload `xrpFiles/main.py` and `xrpFiles/xrp_raw_sensors.py` to the XRP (XRPCode or Thonny).
  It joins the first Wi-Fi network in `WIFI_NETWORKS` (top of `xrp_raw_sensors.py`) that's in range
  and sends its encoder and IMU readings to the laptop.
- **Camera (Raspberry Pi):** the Pi streams the Camera Module 3 Wide over RTSP (MediaMTX) at 1280x720.
  Set its address in `PI_IP` at the top of `Scripts/NetworkReceiver.gd`.
- **Laptop:** on the same Wi-Fi network as the XRP and the Pi.
- **Camera calibration** (after changing the camera or its resolution): run
  `python Scripts/calibrate_camera.py` with the ChArUco board, then copy the numbers it prints into
  `Camera_params` in `Scripts/laptop_fusion.py` and the `CAM_*` values in `Scripts/NetworkReceiver.gd`.

# Playing

## Tracks
- **Circuit:** the built-in track, with scenery around it (grandstands, barriers, trees).
- **Moonside:** the same track at night, in neon.
- **Custom tracks:** built in the Track Builder and picked with **Custom Track** on the kart select
  screen. They're saved in `~/Library/Application Support/Godot/app_userdata/AR Kart Racing/tracks/`
  (each `.tscn` with a `.json` of its AprilTags). Deleting one in the picker deletes both.

## Building a track
1. Park where the lap will start, facing forward, with an AprilTag **60–90 cm in front of the kart**,
   then press **START BUILDING!**
2. Drive one lap, slowly past every tag (tags are only used within 1 m).
3. Come back into the checkered circle, line up the way you started, and press **FINISH TRACK**.
4. Check the preview: every tag along the lap should be on it. If one is missing, press
   **RESTART** and drive it again.

## Racing in AR
- **Park at the start with a tag in view and keep still during the countdown.** The tags work out
  exactly where the kart is, so it doesn't need to be parked perfectly.
- **After carrying the XRP around, restart it on the floor** and leave it still for about 5 seconds.
  Being carried can leave its gyro reporting a constant turn: the kart then curls off to one side in
  the game while the real one goes straight.
- Turn off the Mac's **Low Power Mode** (System Settings → Battery) and plug in the charger.
- The Wi-Fi matters most: keep the router close to the track, and use 5 GHz or Ethernet if you can.

## Steering wheel
- **Gas / brake pedals and the wheel** drive the kart.
- **PS button** (G29) or **right paddle:** use an item.
- **Menus:** the d-pad moves between buttons, turning the wheel steps through them, and the gas
  pedal or **A / cross** presses one. **B / circle** or **Options** goes back.

# Settings worth knowing

| Setting | Where | What it does |
| :--- | :--- | :--- |
| `CAMERA_LATENCY_S` (0.17) | `Scripts/laptop_fusion.py` | How old a camera frame is when it arrives. If the AR objects move before the video in turns, raise it by 0.02; after the video, lower it. |
| `TAG_SMOOTH_S` (0.5) | `Scripts/laptop_fusion.py` | How gradually the tags' corrections are eased in. |
| `TAG_HEADING_GAIN` (0.03) / `TAG_PARKED_GAIN` (0.25) | `Scripts/laptop_fusion.py` | How hard each tag reading turns the kart while driving / while parked at the start. |
| `VIDEO_HOLD_S` (0.04) | `Scripts/laptop_fusion.py` | Holds each frame briefly so the video runs evenly. 0 for the least delay. |
| `AR_VIDEO_DELAY_S` (0.15) | `Scripts/NetworkReceiver.gd` | Only used for frames that come without the kart's position (no XRP). |
| `SPEEDSCALE` (0.8) | `Scripts/Characters/EnemyAi.cs` | Enemy kart speed (1 = full speed). |
| `RISE_S` (0.5) | `Scenes/GameplayScenes/track_loader.gd` | How long a track's neon buildings take to rise out of the ground. |

# When something's wrong
- **Logs:** `xrpfall2025/fusion.log` (camera, tags, tracking), `xrpfall2025/wheel_bridge.log`
  (steering wheel), and the game's own in `~/Library/Application Support/Godot/app_userdata/AR Kart Racing/logs/`.
- **`[Tag]` lines** in `fusion.log` show how far each tag puts the kart from where fusion thought it
  was. A few cm is normal; a tag that's always far off has probably moved since the track was built.
- **`[Timing]` lines** show how late the XRP's packets and the camera's frames arrived. Frequent
  delays over 100 ms mean the Wi-Fi is struggling.
- **Wheel connected but not working:** wait about 10 seconds (the bridge reconnects to it by
  itself), then unplug it and plug it back in.

