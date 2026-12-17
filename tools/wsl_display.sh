#!/bin/bash
# Inside WSL: an invisible X display (:99) with the agent panel full screen in Chrome.
# Keeps running until killed; Skydive (freefall --mode linux) is pointed at DISPLAY=:99.
# Needs tools/tunnel_win.py running on Windows so 127.0.0.1:8766 here reaches the panel on Windows :8765.
# (Not 8765 inside WSL: WSL mirrors listening ports to Windows localhost and would take the panel port.)
DISP=${DISP:-:99}
W=${W:-2048}
H=${H:-1280}
HERE="$(cd "$(dirname "$0")" && pwd)"
LOG=${LOG:-/tmp/skydive-display}
mkdir -p "$LOG"

unset WAYLAND_DISPLAY
export DISPLAY=$DISP XDG_SESSION_TYPE=x11

pkill -f "Xvfb $DISP" 2>/dev/null; pkill -f tunnel_wsl.py 2>/dev/null; pkill -f skydive-panel-profile 2>/dev/null
sleep 1
Xvfb "$DISP" -screen 0 ${W}x${H}x24 -nolisten tcp +extension RANDR > "$LOG/xvfb.log" 2>&1 &
python3 "$HERE/tunnel_wsl.py" 18765 8766 > "$LOG/tunnel.log" 2>&1 &
sleep 2

for i in $(seq 1 30); do
  curl -s -m 3 -o /dev/null http://127.0.0.1:8766/api/state && break
  sleep 1
done
echo "panel reachable: $(curl -s -m 3 -o /dev/null -w '%{http_code}' http://127.0.0.1:8766/api/state)"

rm -rf /tmp/skydive-panel-profile
google-chrome --user-data-dir=/tmp/skydive-panel-profile --no-first-run --no-default-browser-check \
  --password-store=basic --disable-features=Translate,MediaRouter --noerrdialogs --disable-infobars \
  --disable-session-crashed-bubble --force-device-scale-factor=1 \
  --window-position=0,0 --window-size=${W},${H} --kiosk http://127.0.0.1:8766/ > "$LOG/chrome.log" 2>&1 &

echo "display $DISP ${W}x${H} up; logs in $LOG"
wait
