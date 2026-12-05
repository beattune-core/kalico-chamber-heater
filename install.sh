#!/usr/bin/env bash
# Install kalico-chamber-heater into a Kalico checkout by symlinking the plugin.
# Usage: ./install.sh [KLIPPER_DIR]   (default: ~/klipper). Safe to run repeatedly.
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
KLIPPER_DIR="${1:-$HOME/klipper}"
PLUGINS_DIR="$KLIPPER_DIR/klippy/plugins"
EXCLUDE_LINE="klippy/plugins/chamber_heater"

if [ ! -d "$PLUGINS_DIR" ]; then
    echo "Error: $PLUGINS_DIR not found." >&2
    echo "Kalico required: this plugin needs a Kalico checkout with klippy/plugins." >&2
    echo "Pass the checkout path as the first argument if it is not $HOME/klipper." >&2
    exit 1
fi

if [ -e "$PLUGINS_DIR/chamber_heater" ] && [ ! -L "$PLUGINS_DIR/chamber_heater" ]; then
    echo "Error: $PLUGINS_DIR/chamber_heater exists and is not a symlink; move it away and rerun." >&2
    exit 1
fi

ln -sfn "$REPO_DIR/chamber_heater" "$PLUGINS_DIR/chamber_heater"
echo "Linked $PLUGINS_DIR/chamber_heater -> $REPO_DIR/chamber_heater"

EXCLUDE_FILE="$KLIPPER_DIR/.git/info/exclude"
if [ -d "$KLIPPER_DIR/.git/info" ]; then
    if ! grep -qxF "$EXCLUDE_LINE" "$EXCLUDE_FILE" 2>/dev/null; then
        if [ -s "$EXCLUDE_FILE" ] && [ -n "$(tail -c1 "$EXCLUDE_FILE")" ]; then
            echo >> "$EXCLUDE_FILE"
        fi
        echo "$EXCLUDE_LINE" >> "$EXCLUDE_FILE"
        echo "Added $EXCLUDE_LINE to $EXCLUDE_FILE"
    fi
else
    echo "Note: $KLIPPER_DIR/.git/info not found; skipped git exclude."
fi

cat <<SNIPPET

Optional: let Moonraker update the plugin. Add to moonraker.conf:

[update_manager chamber_heater]
type: git_repo
path: $REPO_DIR
origin: https://github.com/beattune-core/kalico-chamber-heater.git
primary_branch: main
managed_services: klipper

Next: add a [chamber_heater] section (see examples/chamber_heater.cfg),
then restart Klipper.
SNIPPET
