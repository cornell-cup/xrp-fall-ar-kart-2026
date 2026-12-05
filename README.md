# AR Kart Racing

This repository contains the code for AR Kart Racing: the interactive racing game integrated with an XRP robot kart attached to a camera for an immersive AR experience!

### Start: September 9, 2025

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

# How to Set Up Godot 

## Python Environment(if you don't already have one):
```bash
conda create -n ar-kart python=3.11 -y
conda activate ar-kart
```

## Install Packages
```bash
pip install numpy opencv-python-headless pupil-apriltags pyinstaller pygame pyusb libusb-package
python -c "import cv2, numpy, pupil_apriltags, PyInstaller, usb, libusb_package; print('OK')"
```
`pyusb` and `libusb-package` are for the Thrustmaster TMX wheel: macOS has no driver for it, so the game runs `Scripts/wheel_bridge.py` to read it over USB.

## generate and move script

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
new files; after that it starts in about a second. If `fusion/` is missing, the game falls back to
an old single-file `laptop_fusion` next to the project.
