#!/usr/bin/env bash
# Turn on Foxglove Remote Access for the always-on recorder: the arm then shows under Foxglove > Open connection > Remote Access.
# Copy the device token in app.foxglove.dev (Settings > Devices > bam-arm > device tokens), then run this. It saves the
# clipboard to ~/.config/foxglove/device_token (mode 600), restarts data-recorder.service and prints the gateway's state.
# WHY the clipboard: the token is a secret, so it never goes on a command line, into a chat or into a repo.
set -euo pipefail
token="$(xclip -selection clipboard -o 2>/dev/null | tr -d '[:space:]')"
case "$token" in
  fox_dt_*) ;;
  *) echo "The clipboard does not hold a Foxglove device token (they start with fox_dt_). Copy it, then run this again." >&2; exit 2 ;;
esac
install -d -m 700 "$HOME/.config/foxglove"
( umask 077; printf '%s\n' "$token" > "$HOME/.config/foxglove/device_token" )
systemctl --user restart data-recorder.service
for _ in $(seq 20); do
  sleep 1
  state="$(/home/bam/.local/bin/robot-view bam-arm --foxglove 2>/dev/null | grep 'remote access' || true)"
  case "$state" in *off*|"") ;; *) break ;; esac
done
echo "saved ~/.config/foxglove/device_token; ${state:-recorder not up yet: run robot-view bam-arm --foxglove}"
