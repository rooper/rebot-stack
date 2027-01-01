#!/usr/bin/env bash
# Virtual display + browser access for RViz: http://127.0.0.1:6080/vnc.html?autoconnect=1&resize=remote
set -e
Xtigervnc :1 -geometry 1600x1000 -depth 24 -SecurityTypes None -localhost yes -AlwaysShared >/tmp/xvnc.log 2>&1 &
sleep 1
DISPLAY=:1 fluxbox >/tmp/fluxbox.log 2>&1 &
websockify --web /usr/share/novnc "${VNC_BIND:-0.0.0.0}":6080 localhost:5901 >/tmp/websockify.log 2>&1 &
ln -sf /usr/share/novnc/vnc.html /usr/share/novnc/index.html
echo "noVNC on :6080"
