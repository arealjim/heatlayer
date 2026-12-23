#!/bin/sh
# SPDX-License-Identifier: MIT
# Install heatlayer for the current user, on the Steam Frame itself:
#   ~/.local/share/heatlayer/       the program, its libraries, heatlayer-overlay (built here with g++), and
#                                   share/camera-default.json, the camera model used when you have no
#                                   ~/.config/heatlayer/camera.json of your own (docs/camera-json.md)
#   ~/.local/bin/heatlayer          the command
#   ~/.config/systemd/user/heatlayer-dash.service
#                                   the Thermal page in the SteamVR dashboard, enabled and started
# Everything goes in your home folder: no root, and SteamOS updates (which replace the system partition)
# leave it in place. Your settings in ~/.config/heatlayer/ are kept across updates and uninstalls.
#   ./install.sh               install, or update in place
#   ./uninstall.sh [--purge]   stop it and remove everything install.sh put in place (--purge: your settings too);
#                              also as ~/.local/share/heatlayer/uninstall.sh, and ./install.sh --uninstall
# Nothing here or in the program uses the network: the build is local and the program opens no network sockets.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
name=heatlayer
share="$HOME/.local/share/$name"
bindir="$HOME/.local/bin"
unitdir="$HOME/.config/systemd/user"
unit="$name-dash.service"
steamvr="${STEAMVR:-/opt/steamvr}"

case "${1:-}" in
    --uninstall|--remove) shift; exec "$here/uninstall.sh" "$@" ;;     # the same as ./uninstall.sh [--purge]
    "") ;;
    *) echo "usage: install.sh [--uninstall [--purge]]" >&2; exit 2 ;;
esac

headers=""
for d in "${OPENVR_HEADERS:-}" "$steamvr/tools/hellovr_vulkan_linux/src/openvr/headers" "$here/third_party/openvr"; do
    if [ -n "$d" ] && [ -f "$d/openvr.h" ]; then headers=$d; break; fi
done
libdir="$steamvr/bin/linuxarm64"
[ -f "$libdir/libopenvr_api.so" ] || libdir="$steamvr/bin/linux64"
if [ -z "$headers" ] || [ ! -f "$libdir/libopenvr_api.so" ]; then
    echo "install.sh: SteamVR's OpenVR files were not found under $steamvr (set STEAMVR or OPENVR_HEADERS)" >&2
    exit 1
fi
command -v g++ >/dev/null || { echo "install.sh: g++ is needed to build heatlayer-overlay" >&2; exit 1; }

if [ -e "$bindir/$name" ] && [ "$(readlink "$bindir/$name" 2>/dev/null)" != "$share/bin/$name" ]; then
    echo "install.sh: $bindir/$name exists and is not ours; move it away first" >&2
    exit 1
fi
tmp="$share.new"
rm -rf "$tmp"
mkdir -p "$tmp/bin" "$tmp/lib" "$tmp/share" "$bindir" "$unitdir"
cp -L "$here/bin/$name" "$tmp/bin/"
cp -L "$here"/lib/*.py "$tmp/lib/"
cp -L "$here/share/camera-default.json" "$tmp/share/"
cp -L "$here/uninstall.sh" "$tmp/"
echo "building heatlayer-overlay..."
nice -n 10 g++ -O2 -o "$tmp/heatlayer-overlay" "$here/src/heatlayer-overlay.cpp" -I"$headers" \
    -L"$libdir" -lopenvr_api -lEGL -lGLESv2 -lgbm -Wl,-rpath,"$libdir"
"$share/bin/$name" stop >/dev/null 2>&1 || true      # built fine: now replace the running copy
rm -rf "$share"
mv "$tmp" "$share"
ln -sfn "$share/bin/$name" "$bindir/$name"
install -m 644 "$here/systemd/$unit" "$unitdir/$unit"
if systemctl --user daemon-reload 2>/dev/null; then
    systemctl --user enable "$unit"
    systemctl --user restart "$unit"
else
    echo "install.sh: no systemd user session here, so the Thermal page is not enabled yet; from the headset's own" >&2
    echo "session run:  systemctl --user enable --now $unit" >&2
fi
echo "$name installed. In the headset: open the SteamVR dashboard and pick the Thermal page,"
echo "or run:  $name toggle"
case ":$PATH:" in *":$bindir:"*) ;; *) echo "($bindir is not on your PATH; use the full path, or add it)" ;; esac
