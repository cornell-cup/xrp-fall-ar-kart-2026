"""Add portable XRP, camera and wheel support to a Godot Windows x64 export."""
import hashlib
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import urllib.request
import zipfile

PROJECT = Path(__file__).resolve().parent / "xrpfall2025"
PYTHON_URL = "https://www.python.org/ftp/python/3.13.12/python-3.13.12-embed-amd64.zip"
PYTHON_SHA256 = "76f238f606250c87c6beac75dccd35ee99070a13490555936abb6cb64ecce3d0"
PACKAGES = [
    "numpy==2.2.6", "scipy==1.15.3", "opencv-python-headless==4.12.0.88",
    "pupil-apriltags==1.0.4.post11", "pyusb==1.3.1", "libusb-package==1.0.30.1",
    "importlib-resources==6.5.2", "hidapi==0.16.0",
]
SCRIPTS = [
    "laptop_fusion.py", "fusion_config.py", "fusion_core.py", "fusion_drive_guard.py",
    "fusion_camera_pipeline.py", "fusion_ackermann_simple_ekf.py", "fusion_car_model.py",
    "fusion_tag_map.py", "tag_map.json", "fusion_track_mapper.py", "fusion_slam_build_map.py",
    "fusion_wheel_bridge.py",
]


def package(export):
    runtime = export / "fusion"
    scripts = export / "Scripts" / "Python"
    runtime.mkdir()
    scripts.mkdir(parents=True)
    for name in SCRIPTS:
        shutil.copy2(PROJECT / "Scripts" / "Python" / name, scripts)
    with tempfile.TemporaryDirectory() as temp:
        archive = Path(temp) / "python.zip"
        urllib.request.urlretrieve(PYTHON_URL, archive)
        if hashlib.sha256(archive.read_bytes()).hexdigest() != PYTHON_SHA256:
            raise ValueError("Unexpected Python runtime checksum")
        with zipfile.ZipFile(archive) as source:
            source.extractall(runtime)
    (runtime / "python313._pth").write_text("python313.zip\n.\n../Scripts/Python\nLib/site-packages\n", encoding="ascii")
    packages = runtime / "Lib" / "site-packages"
    subprocess.run([
        sys.executable, "-m", "pip", "install", "--target", str(packages),
        "--platform", "win_amd64", "--implementation", "cp", "--python-version", "3.13",
        "--abi", "cp313", "--only-binary=:all:", "--no-compile", "--no-deps", *PACKAGES,
    ], check=True)
    for pattern in ("cv2/opencv_videoio_ffmpeg*_64.dll", "pupil_apriltags/lib/apriltag.dll",
                    "libusb_package/libusb-1.0.dll", "hid.*.pyd"):
        if not any(packages.glob(pattern)):
            raise FileNotFoundError(pattern)


def build(source):
    release = PROJECT / "export/windows"
    output = release.with_name("xrpFall2025-Windows-x64.zip")
    release.parent.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=release.parent) as temp:
        stage = Path(temp)
        app = stage / "windows"
        app.mkdir()
        data = "data_xrpFall2025_windows_x86_64"
        files = ("xrpFall2025.exe", "xrpFall2025.pck")
        for name in files:
            shutil.copy2(source / name, app)
        shutil.copytree(source / data, app / data)
        package(app)
        # level_data.gd adds these to the player's tracks on the first launch
        shutil.copytree(PROJECT / "demo_tracks", app / "tracks", ignore=shutil.ignore_patterns(".*"))
        archive = Path(shutil.make_archive(str(stage / "release"), "zip", stage, "windows"))
        with zipfile.ZipFile(archive) as zip_file:
            bad = zip_file.testzip()
            if bad:
                raise ValueError(f"Corrupt Windows archive entry: {bad}")

        # Publish the same bundle unpacked and zipped. Roll back if Windows locks either output.
        previous = stage / "previous"
        if release.exists():
            release.rename(previous)
        try:
            app.rename(release)
            archive.replace(output)
        except OSError:
            if not app.exists():
                release.rename(app)
            if previous.exists():
                previous.rename(release)
            raise

        if source == PROJECT / ".godot":
            for name in (*files, data):
                (source / name).rename(stage / name)
    print(f"Packaged {release} and {output}")


if __name__ == "__main__":
    build(Path(sys.argv[1]) if len(sys.argv) > 1 else PROJECT / ".godot")
