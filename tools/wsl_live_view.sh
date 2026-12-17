#!/bin/bash
# Inside WSL: view-only live stream of the invisible display :99 in a browser (noVNC).
# Open on Windows: http://localhost:6080/vnc.html?autoconnect=1&view_only=1&resize=scale
# x11vnc listens on WSL localhost only and is view-only; nothing typed in the viewer reaches Skydive's screen.
LOG=/tmp/skydive-display
mkdir -p "$LOG"
# WSLg exports a Wayland session; x11vnc refuses to run if it sees one.
unset WAYLAND_DISPLAY
export XDG_SESSION_TYPE=x11 DISPLAY=:99
pkill -9 -x x11vnc 2>/dev/null; pkill -f "websockify.*6080" 2>/dev/null
sleep 1
x11vnc -display :99 -viewonly -shared -forever -nopw -localhost -rfbport 5900 -quiet -noxdamage \
  > "$LOG/x11vnc.log" 2>&1 &
sleep 2
websockify --web /usr/share/novnc 0.0.0.0:6080 localhost:5900 > "$LOG/websockify.log" 2>&1 &
sleep 2
echo "live view: http://localhost:6080/vnc.html?autoconnect=1&view_only=1&resize=scale"
wait
