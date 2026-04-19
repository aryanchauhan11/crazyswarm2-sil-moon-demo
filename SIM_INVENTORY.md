# Crazyswarm2 SIL simulation — what lives where

Scope: **Crazyswarm2** `backend:=sim` (SIL + RViz). **Jackal** is a **virtual point** only (`jackal_point` TF + marker), not Clearpath/Gazebo.

After cloning, treat **this repository root** as `CRAZY_SWARM_SIM` (or copy files to `~/crazyswarm2_sim`). Replace `$HOME` paths below with your machine.

## Files in this repo

| Item | Path (in repo) | Purpose |
|------|----------------|--------|
| Swarm list + sim params | `crazyflies.yaml` | Three robots (`cf1`–`cf3`), `initial_position`, `reference_frame: world` |
| MoCap vendor YAML | `motion_capture.yaml` | Required by launch; unused for pose when `mocap:=False` |
| Simple circle (CF only) | `circle_three.py` | Three CFs orbit the origin |
| Jackal point + orbit | `jackal_point_orbit.py` | TF `world`→`jackal_point`, marker `/jackal_point/marker`; hold at (2,0) until service |
| Moons demo | `moons_demo.py` | TF-driven moons; `--ros-args -p use_sim_time:=true` |

## System (apt) — install / remove

| Component | Install | Remove |
|-----------|---------|--------|
| ROS 2 Humble | `sudo apt install ros-humble-ros-base ros-dev-tools` | `sudo apt purge ros-humble-ros-base ros-dev-tools` |
| Crazyswarm2 / sim | `sudo apt install ros-humble-crazyflie ros-humble-crazyflie-sim ros-humble-crazyflie-py ros-humble-motion-capture-tracking` | `sudo apt purge 'ros-humble-crazyflie*' ros-humble-motion-capture-tracking` |

## SIL firmware Python bindings (`cffirmware`)

| Item | Typical path | Remove |
|------|--------------|--------|
| Firmware checkout + build | `$HOME/crazyflie-firmware` | `rm -rf` that directory |
| `PYTHONPATH` | `$HOME/crazyflie-firmware/build` | remove from shell rc |

## One-liners

Use `${CRAZY_SWARM_SIM}` pointing at the **cloned repo directory** (see `README.md`).

Upstream `crazyflie/launch/launch.py` compares `rviz` / `gui` / `teleop` to **`True`** (capital T).
