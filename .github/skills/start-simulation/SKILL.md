---
name: start-simulation
description: Start or check the Windows Docker Compose Gazebo simulation and its noVNC desktop, optionally with SLAM and Nav2. Never drive the rover.
---

Run PowerShell from the repository root.

1. Check `docker info --format '{{.OSType}}'`. If Docker Desktop is stopped, run `docker desktop start` and wait for `linux`.
2. Check `docker compose -f compose.sim.yaml ps --status running --services`. Reuse a running `simulation`; do not recreate it. Confirm before resetting a session or switching stacks: restarting SLAM clears the current map.
3. If not running, set `$env:SIM_STACK = 'gazebo'` (or `'slam'` for SLAM/Nav2) and run `docker compose -f compose.sim.yaml up -d --build`.
4. Verify `http://localhost:6080/vnc.html` responds and the following returns `rtt_rover`. Allow time for startup. On failure inspect `docker compose -f compose.sim.yaml logs --tail 50`.

```powershell
docker compose -f compose.sim.yaml exec -T simulation bash -c '. /opt/ros/jazzy/setup.bash; timeout 15 gz topic -e -t /world/mars_yard/dynamic_pose/info -n 1 --json-output' | Select-String -Quiet 'rtt_rover'
```

Return the desktop link. Leave motion to `control-rover`.
