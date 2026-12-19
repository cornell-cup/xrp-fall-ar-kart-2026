# AR Kart Racing

This repository contains the code for AR Kart Racing: the interactive racing game integrated with an XRP robot kart attached to a camera for an immersive AR experience!

# Contributors

## Cornell Cup Robotics
- Rishi Yennu
- Lalo Esparza
- Hyelharra Banu
- Sandhya Augustine
- Zachary Labib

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
`pyusb`, `libusb-package` and `hidapi` are for the steering wheels. macOS can't use a Thrustmaster TMX or a Logitech G29 as a game controller, so the game runs `Scripts/Python/fusion_wheel_bridge.py` to read them (TMX over USB, G29 through hidapi; put the G29's switch on **PC**, or **PS3** on older wheels). Check a wheel's raw readings with `python Scripts/Python/fusion_wheel_bridge.py --dump`.

When you run the game from the Godot editor, it starts `Scripts/Python/laptop_fusion.py` (the camera and
localization) with the `ar-kart` conda Python automatically. If it can't find that Python (the Godot
output says "No ar-kart Python found"), set `FUSION_PYTHON` near the top of
`Scripts/Core/NetworkReceiver.gd` to the output of `conda activate ar-kart && which python`.

## Building fusion for an exported game

For a self-contained release, see [macOS export](#macos-export) or [Windows x64 export](#windows-x64-export).

Only needed for an exported game (or a machine without the conda environment); the editor runs the
Python script directly.

macOS / Linux:
```bash
cd xrpfall2025/Scripts/Python
pyinstaller --clean --noconfirm laptop_fusion.spec
cd ../..
rm -rf fusion
mv Scripts/Python/dist/laptop_fusion fusion
touch fusion/.gdignore
```

Windows (PowerShell):
```powershell
cd xrpfall2025\Scripts\Python
pyinstaller --clean --noconfirm laptop_fusion.spec
cd ..\..
Remove-Item -Recurse -Force fusion -ErrorAction SilentlyContinue
Move-Item Scripts\Python\dist\laptop_fusion fusion
New-Item fusion\.gdignore -ItemType File
```

The spec bundles `Scripts/Python/tag_map.json` for Circuit and Moonside. Rebuild after changing the map or fusion code. The game and fusion have to
agree on the video format, so an old build shows no camera picture.

`fusion/.gdignore` stops the Godot editor from trying to import the hundreds of library files
inside the folder. The first launch after a rebuild can take ~30 s on macOS while it checks the
new files; after that it starts in about a second. An exported game uses `fusion/` first and falls
back to the Python script if it's missing; the editor does it the other way round.

## macOS export

Open [`xrpfall2025/export/xrpFall2025.app`](xrpfall2025/export/xrpFall2025.app) or extract
`xrpfall2025/export/xrpFall2025-macOS.zip`. The same app supports the steering wheel, XRP,
camera and **Play Offline**. Join the AR-Kart network for the XRP and camera.

To rebuild, install the matching **Godot 4.4.1 .NET export templates**. In **Project → Export → macOS**,
export a release to the preset path `.godot/xrpFall2025.app` inside the Godot project.
Then run these commands from the repository root.

```bash
conda activate ar-kart
./package_macos.sh
```

The script packages the helpers and default tag map, verifies the signature and ZIP, then replaces
the app and archive in `export/`. It removes the intermediate Godot build after packaging.
The Python environment must match the Mac’s architecture. Build on Apple Silicon for Apple Silicon
or on Intel for Intel. Logs are in `~/Library/Application Support/Godot/app_userdata/AR Kart Racing/`.

## Windows x64 export

Run [`xrpfall2025/export/windows/xrpFall2025.exe`](xrpfall2025/export/windows/xrpFall2025.exe)
or extract the entire `xrpFall2025-Windows-x64.zip` and run `windows/xrpFall2025.exe`.
Keep the folder together. On the first launch from a folder, click **Allow** when Windows asks about network access (for the game and Python), or the XRP can't connect. The same game supports the XRP, camera, steering wheel and **Play Offline**.
The bundled Python runtime runs the helpers without a system Python installation.
Tracks in `xrpfall2025/demo_tracks/` (Demo Track) are bundled too, and appear under **Load from Track Builder** after the first launch.

To rebuild, install the matching **Godot 4.4.1 .NET export templates**. In **Project → Export → Windows Desktop**,
export a release to the preset path `.godot/xrpFall2025.exe` inside the Godot project.
Close the game, then run `python package_windows.py` from the repository root with Python 3 and pip.
The script downloads the Windows x64 Python runtime and dependencies, verifies the ZIP, and publishes
the same build to `xrpfall2025/export/windows/` and `xrpfall2025/export/xrpFall2025-Windows-x64.zip`.
It removes the intermediate Godot files after packaging. Logs are in
`%APPDATA%\Godot\app_userdata\AR Kart Racing\`.

The Logitech G29 uses HID in PC or PS3 mode. The Thrustmaster TMX uses libusb and
requires the USB interface to be accessible to the bridge. A Windows driver that holds
the device exclusively can prevent detection.

## The kart

- **XRP:** upload `xrpFiles/main.py` and `xrpFiles/xrp_raw_sensors.py` to the XRP (XRPCode or Thonny).
  It joins the first Wi-Fi network in `WIFI_NETWORKS` (top of `xrp_raw_sensors.py`) that's in range
  and sends its encoder and IMU readings to the laptop.
- **Camera (Raspberry Pi):** the Pi streams the Camera Module 3 Wide over RTSP (MediaMTX) at 1280x720.
  Set its address in `PI_IP` at the top of `Scripts/Core/NetworkReceiver.gd`.
  To set up a Pi, copy `piFiles/pi_setup.sh` to it and run `bash pi_setup.sh` (it asks for the AR-Kart
  Wi-Fi password; `bash pi_setup.sh check` shows the camera and Wi-Fi status).
- **Laptop:** on the same Wi-Fi network as the XRP and the Pi.
- **Camera calibration** (after changing the camera or its resolution): run
  `python Scripts/Python/Tools/calibrate_camera.py` with the ChArUco board, then copy the numbers it prints into
  `Camera_params` in `Scripts/Python/fusion_config.py` and the `CAM_*` values in `Scripts/Core/ar_camera.gd`.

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
| `CAMERA_LATENCY_S` (0.17) | `Scripts/Python/fusion_config.py` | How old a camera frame is when it arrives. If the AR objects move before the video in turns, raise it by 0.02; after the video, lower it. |
| `TAG_SMOOTH_S` (0.5) | `Scripts/Python/fusion_config.py` | How gradually the tags' corrections are eased in. |
| `TAG_HEADING_GAIN` (0.03) / `TAG_PARKED_GAIN` (0.25) | `Scripts/Python/fusion_config.py` | How hard each tag reading turns the kart while driving / while parked at the start. |
| `TAG_PARKED_MAX_HEADING_DEG` (15) | `Scripts/Python/fusion_config.py` | While parked at the start, tag headings further off than this are ignored. A close tag can read a steady wrong heading from the start line. |
| `TAG_RECOVER_MIN_TAGS` (2) | `Scripts/Python/fusion_config.py` | A tag whose heading is steadily over 25° off is ignored as mis-mapped, unless this many different tags agree on the offset. Then the heading is corrected (after a bad start or a bump). 0 = off. |
| `VIDEO_HOLD_S` (0.020) | `Scripts/Python/fusion_config.py` | Starts playback with a 20 ms buffer. It adapts to frame timing between `VIDEO_MIN_HOLD_S` (10 ms) and `VIDEO_MAX_HOLD_S` (40 ms). |
| `AR_VIDEO_DELAY_S` (0.15) | `Scripts/Core/ar_camera.gd` | Only used for frames that come without the kart's position (no XRP). |
| `SPEEDSCALE` (0.8) | `Scripts/Gameplay/Characters/EnemyAi.cs` | Enemy kart speed (1 = full speed). |
| `RISE_S` (0.5) | `Scenes/GameplayScenes/track_loader.gd` | How long a track's neon buildings take to rise out of the ground. |

# When something's wrong
- **Logs:** `xrpfall2025/fusion.log` (camera, tags, tracking), `xrpfall2025/wheel_bridge.log`
  (steering wheel), and the game's own in `~/Library/Application Support/Godot/app_userdata/AR Kart Racing/logs/`.
- **`[Tag]` lines** in `fusion.log` show how far each tag puts the kart from where fusion thought it
  was. A few cm is normal; a tag that's always far off has probably moved since the track was built.
- **`[Timing]` lines** show how late the XRP's packets and the camera's frames arrived. Frequent
  delays over 100 ms mean the Wi-Fi is struggling.
- **`[Video]` lines** in `fusion.log` show incoming FPS, gaps between decoded frames, the buffer target,
  actual queue wait, skipped frames and time spent packing and sending video. A 210 ms gap counts
  in all three gap totals. Compare these with Godot's maximum frame gap and image update time to
  see where a pause started. These measurements exclude camera capture and physical display delay.
- **Wheel connected but not working:** wait about 10 seconds (the bridge reconnects to it by
  itself), then unplug it and plug it back in.

