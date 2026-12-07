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
