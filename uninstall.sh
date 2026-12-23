#!/bin/sh
# SPDX-License-Identifier: MIT
# Remove heatlayer: stop the view and the dashboard page, then delete what install.sh put in place:
#   ~/.local/share/heatlayer/                    the program
#   ~/.local/bin/heatlayer                       the command (only if it is our link)
#   ~/.config/systemd/user/heatlayer-dash.service the page's user service (disabled first)
#   $XDG_RUNTIME_DIR/heatlayer/                  the live files in RAM (normally gone already when the view stops)
# Your settings in ~/.config/heatlayer/ (view.json, camera.json) are kept, so a reinstall picks up where you were.
#   ./uninstall.sh           remove the program, keep your settings
#   ./uninstall.sh --purge   remove your settings too
# (install.sh copies this file to ~/.local/share/heatlayer/uninstall.sh, so it works without the source folder.)
set -eu
name=heatlayer
share="$HOME/.local/share/$name"
bindir="$HOME/.local/bin"
unitdir="$HOME/.config/systemd/user"
unit="$name-dash.service"
config="${XDG_CONFIG_HOME:-$HOME/.config}/$name"
purge=0
case "${1:-}" in
    --purge) purge=1 ;;
    "") ;;
    *) echo "usage: uninstall.sh [--purge]" >&2; exit 2 ;;
esac

[ -x "$share/bin/$name" ] && "$share/bin/$name" stop >/dev/null 2>&1 || true
if [ -f "$unitdir/$unit" ]; then
    systemctl --user disable --now "$unit" >/dev/null 2>&1 || true
fi
rm -rf "$share"
rm -f "$unitdir/$unit"
rmdir "$unitdir" "$HOME/.config/systemd" 2>/dev/null || true      # only if we left them empty
if [ -L "$bindir/$name" ] && [ "$(readlink "$bindir/$name")" = "$share/bin/$name" ]; then
    rm -f "$bindir/$name"
fi
if [ -n "${XDG_RUNTIME_DIR:-}" ] && [ -d "$XDG_RUNTIME_DIR/$name" ] && [ ! -L "$XDG_RUNTIME_DIR/$name" ]; then
    rm -rf "$XDG_RUNTIME_DIR/$name"
fi
systemctl --user daemon-reload >/dev/null 2>&1 || true
if [ "$purge" = 1 ]; then
    rm -rf "$config"
    echo "$name removed, with your settings"
else
    if [ -d "$config" ]; then
        echo "$name removed (your settings stay in $config/; ./uninstall.sh --purge removes them too)"
    else
        echo "$name removed"
    fi
fi
