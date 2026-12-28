#!/usr/bin/env bash
set -euo pipefail

mkdir -p "${ROS_HOME}" "${ROS_LOG_DIR}"
mkdir -p /tmp/runtime-root
chmod 700 /tmp/runtime-root
export XDG_RUNTIME_DIR=/tmp/runtime-root
bash /usr/local/bin/start-desktop.sh &
for _ in $(seq 1 30); do
    if xdpyinfo -display :0 >/dev/null 2>&1; then
        break
    fi
    sleep 1
done
xdpyinfo -display :0 >/dev/null
sleep 2
exec /usr/local/bin/start-simulation.sh
