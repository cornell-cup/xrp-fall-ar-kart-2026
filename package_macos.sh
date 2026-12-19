#!/bin/bash
# Package a locally signed Godot .app with native helpers for the build Mac.
set -euo pipefail
cd "$(dirname "$0")/xrpfall2025"
app="${1:-.godot/xrpFall2025.app}"
out=export/xrpFall2025.app
archive=export/xrpFall2025-macOS.zip
if [[ ! -d "$app/Contents/Resources" ]]; then
    echo "Export macOS from Godot first. Missing $app" >&2
    exit 1
fi
if [[ -e "$app/Contents/Resources/fusion" || -e "$app/Contents/Resources/wheel_bridge" ]]; then
    echo "This app already includes helpers. Export a fresh build from Godot first." >&2
    exit 1
fi
mkdir -p export
stage=$(mktemp -d export/.mac-package.XXXXXXXX)
stage="$PWD/$stage"
trap 'rm -rf -- "$stage"' EXIT
bundle="$stage/xrpFall2025.app"
ditto "$app" "$bundle"
(
    cd Scripts/Python
    python -m PyInstaller --workpath "$stage/work" --distpath "$stage/dist" laptop_fusion.spec
    python -m PyInstaller --workpath "$stage/work" --distpath "$stage/dist" \
        --specpath "$stage" --name wheel_bridge --collect-all libusb_package fusion_wheel_bridge.py
)
resources="$bundle/Contents/Resources"
mv "$stage/dist/laptop_fusion" "$resources/fusion"
mv "$stage/dist/wheel_bridge" "$resources/wheel_bridge"
cmp Scripts/Python/tag_map.json "$resources/fusion/_internal/tag_map.json"
for helper in fusion/laptop_fusion wheel_bridge/wheel_bridge; do
    lipo "$resources/$helper" -verify_arch "$(uname -m)"
done
codesign --force --sign - --preserve-metadata=entitlements "$bundle"
codesign --verify --deep --strict "$bundle"
ditto -c -k --keepParent "$bundle" "$stage/release.zip"
unzip -tq "$stage/release.zip"

# Keep the previous release available until the new bundle and ZIP pass verification.
if [[ -e "$out" ]]; then mv "$out" "$stage/previous.app"; fi
if ! mv "$bundle" "$out"; then
    if [[ -e "$stage/previous.app" ]]; then mv "$stage/previous.app" "$out"; fi
    exit 1
fi
mv -f "$stage/release.zip" "$archive"
if [[ "$app" == .godot/xrpFall2025.app ]]; then mv "$app" "$stage/input.app"; fi
echo "Packaged $out and $archive for $(uname -m)"
