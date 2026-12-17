#!/usr/bin/env sh
# Installs SO101 Studio for this user: ~/.local/opt/so101-studio, a menu entry and the icon.
# Run from the unpacked folder: ./install.sh      Remove: ./install.sh --uninstall
set -eu
HERE="$(cd "$(dirname "$0")" && pwd)"
DEST="${HOME}/.local/opt/so101-studio"
APPS="${XDG_DATA_HOME:-$HOME/.local/share}/applications"
ICONS="${XDG_DATA_HOME:-$HOME/.local/share}/icons/hicolor"

if [ "${1:-}" = "--uninstall" ]; then
  rm -rf "$DEST" "$APPS/so101-studio.desktop"
  for s in 16 32 64 128 256 512; do rm -f "$ICONS/${s}x${s}/apps/so101-studio.png"; done
  echo "SO101 Studio removed. Your calibration and settings stay in ~/.local/share/SO101 Studio."
  exit 0
fi

mkdir -p "$DEST" "$APPS"
cp -R "$HERE/SO101 Studio/." "$DEST/"
for s in 16 32 64 128 256 512; do
  mkdir -p "$ICONS/${s}x${s}/apps"
  cp "$HERE/icons/icon-${s}.png" "$ICONS/${s}x${s}/apps/so101-studio.png"
done
sed "s|@APPDIR@|$DEST|" "$HERE/so101-studio.desktop" > "$APPS/so101-studio.desktop"
chmod +x "$APPS/so101-studio.desktop"
command -v update-desktop-database >/dev/null 2>&1 && update-desktop-database "$APPS" || true
echo "SO101 Studio installed. Open it from your applications menu, or run: \"$DEST/SO101 Studio\""
if ! id -nG | grep -qw dialout; then
  echo "Note: to open the arms' USB boards, add yourself to dialout once: sudo usermod -aG dialout \$USER (then log in again)."
fi
