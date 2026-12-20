#!/usr/bin/env bash
# Run ON the Amiga's Brain, in your own account: makes rtk_fallback a background service that starts with the Brain and waits
# beside your mission app. It starts in WATCH ONLY: nothing is sent to the robot until somebody sets "drive": true in
# ~/rtk_fallback/settings.json. Other apps' folders are only read; no sudo, nothing is installed into the Brain's own Python.
#
#   ./install.sh [folder with GPS routes ...]     install or update (default folder: /mnt/data/tracks)
#   ./install.sh --remove                         stop it and take it out (~/rtk_fallback with its log stays)
set -euo pipefail
PY="${PYTHON:-/farm_ng_image/venv/bin/python3}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DIR="$HOME/rtk_fallback"
UNIT="$HOME/.config/systemd/user/rtk-fallback.service"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"

if [[ "${1:-}" == "--remove" ]]; then
  systemctl --user disable --now rtk-fallback.service || true
  rm -f "$UNIT"
  systemctl --user daemon-reload
  echo "removed (settings and log stay in $DIR)"
  exit 0
fi

"$PY" -c "import farm_ng.canbus, farm_ng.filter, farm_ng.track" || { echo "$PY has no farm-ng SDK: set PYTHON=/path/to/python3"; exit 1; }
[[ $# -gt 0 ]] || set -- /mnt/data/tracks
SETUP="$("$PY" -c 'import json, sys; print(json.dumps({"dir": sys.argv[1], "routes": sys.argv[2:]}))' "$DIR" "$@")"
[[ "$SETUP" != *"'"* ]] || { echo "a folder's name can't have a ' in it"; exit 1; }

mkdir -p "$DIR/code" "$(dirname "$UNIT")"
cp -r "$HERE/rtk_fallback" "$HERE/run.py" "$DIR/code/"
[[ -f "$DIR/settings.json" ]] || echo '{"drive": false, "v_max": 0.3, "max_m": 80, "side_m": 0.25, "off_m": 0.3}' > "$DIR/settings.json"
cat > "$UNIT" <<EOF
[Unit]
Description=Keeps the Amiga on its route when RTK drops (rtk_fallback)
[Service]
ExecStart=$PY -I $DIR/code/run.py '${SETUP//%/%%}'
Restart=on-failure
RestartSec=5
MemoryMax=200M
[Install]
WantedBy=default.target
EOF
systemctl --user daemon-reload
systemctl --user enable rtk-fallback.service
systemctl --user restart rtk-fallback.service
sleep 3
systemctl --user --no-pager status rtk-fallback.service | head -5
cat "$DIR/status.json" 2>/dev/null && echo
[[ "$(loginctl show-user "$(id -un)" -p Linger --value)" == yes ]] || \
  echo "NOTE: the service stops when this account's last login ends. To keep it running: loginctl enable-linger"
