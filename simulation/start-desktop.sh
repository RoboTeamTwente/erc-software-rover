#!/usr/bin/env bash
set -euo pipefail

Xvfb :0 -screen 0 1280x800x24 +extension GLX +render -noreset &
for _ in $(seq 1 30); do
    if xdpyinfo -display :0 >/dev/null 2>&1; then
        break
    fi
    sleep 1
done
xdpyinfo -display :0 >/dev/null

export DISPLAY=:0
dbus-launch --exit-with-session startxfce4 &
x11vnc -display :0 -forever -shared -nopw -localhost -rfbport 5900 &
/usr/share/novnc/utils/novnc_proxy --vnc localhost:5900 --listen 6080
