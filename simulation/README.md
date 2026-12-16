# Windows container simulation

This setup runs ROS 2 Jazzy and Gazebo Harmonic in a Linux container. The virtual
desktop is available in a browser, so a separate Windows X server is not required.
It uses software rendering for compatibility and stores ROS data under
`simulation-data\` in this repository.

In Copilot Chat, use [`/start-simulation`](../.github/skills/start-simulation/SKILL.md)
for Docker and [`/control-rover`](../.github/skills/control-rover/SKILL.md)
for motion, e.g. `/control-rover turn left 90 degrees, then drive forward 2 m`.

## Requirements

- Docker Desktop using its Linux/WSL 2 engine
- Git submodules initialized if building from a fresh clone:

  ```powershell
  git submodule update --init --recursive
  ```

## Start Gazebo

From the repository root in PowerShell:

```powershell
docker compose -f compose.sim.yaml up --build
```

Open [http://localhost:6080/vnc.html](http://localhost:6080/vnc.html) to view the desktop. The
default `SIM_STACK=gazebo` starts Gazebo and the rover without the SLAM/Nav2
stack. Press Ctrl+C in the terminal to stop the container.

## Start the full SLAM and navigation stack

```powershell
$env:SIM_STACK = "slam"
docker compose -f compose.sim.yaml up --build
```

The full stack starts Gazebo, RTAB-Map and Nav2, including their graphical tools.
Close the terminal with Ctrl+C, then reset the option when you want Gazebo only:

```powershell
Remove-Item Env:SIM_STACK
```

## Stop and rebuild

In another PowerShell terminal, stop the container with:

```powershell
docker compose -f compose.sim.yaml down
```

Rebuild after changing source code or container dependencies:

```powershell
docker compose -f compose.sim.yaml build --no-cache
```

The `simulation-data\` directory is generated locally and ignored by Git.
