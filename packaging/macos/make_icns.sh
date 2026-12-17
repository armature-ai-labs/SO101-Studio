#!/usr/bin/env sh
# macOS only: rebuilds desktop/icons/icon.icns with Apple's iconutil, using the hand-drawn 16 and 32 px art
# (Pillow's .icns on other systems scales the big icon down instead).
set -eu
ICONS="$(cd "$(dirname "$0")/../../desktop/icons" && pwd)"
SET="$(mktemp -d)/icon.iconset"
mkdir -p "$SET"
cp "$ICONS/icon-16.png"   "$SET/icon_16x16.png"
cp "$ICONS/icon-32.png"   "$SET/icon_16x16@2x.png"
cp "$ICONS/icon-32.png"   "$SET/icon_32x32.png"
cp "$ICONS/icon-64.png"   "$SET/icon_32x32@2x.png"
cp "$ICONS/icon-128.png"  "$SET/icon_128x128.png"
cp "$ICONS/icon-256.png"  "$SET/icon_128x128@2x.png"
cp "$ICONS/icon-256.png"  "$SET/icon_256x256.png"
cp "$ICONS/icon-512.png"  "$SET/icon_256x256@2x.png"
cp "$ICONS/icon-512.png"  "$SET/icon_512x512.png"
cp "$ICONS/icon-1024.png" "$SET/icon_512x512@2x.png"
iconutil -c icns "$SET" -o "$ICONS/icon.icns"
echo "wrote $ICONS/icon.icns"
