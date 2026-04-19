# Crazyswarm2 SIL + virtual Jackal (moon demo)

ROS 2 **Humble** configs and Python scripts for:

- Three Crazyflies in **`backend:=sim`** (firmware SIL + RViz)
- A **virtual Jackal** as a TF point + RViz marker, holding 2 m away then orbiting a large circle
- **`moons_demo.py`**: Crazyflies take off first, form above the Jackal, then follow it as “moons” using TF `world` → `jackal_point`

## Prerequisites

- Ubuntu 22.04 + ROS 2 Humble
- Apt packages: `ros-humble-crazyflie`, `ros-humble-crazyflie-sim`, `ros-humble-crazyflie-py`, `ros-humble-motion-capture-tracking`
- Bitcraze **`cffirmware`** Python bindings on `PYTHONPATH` (build from [crazyflie-firmware](https://github.com/bitcraze/crazyflie-firmware); see `SIM_INVENTORY.md`)

Clone this repo and use the **repository directory** as `CRAZY_SWARM_SIM` (or copy files under `~/crazyswarm2_sim`).

```bash
export CRAZY_SWARM_SIM="$PWD"   # if you are inside the cloned repo
```

## Three terminals (order: A → B → C)

### Terminal A — Crazyflie SIL + RViz

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH="${HOME}/crazyflie-firmware/build:${PYTHONPATH}"
ros2 launch crazyflie launch.py backend:=sim mocap:=False \
  crazyflies_yaml_file:=${CRAZY_SWARM_SIM}/crazyflies.yaml \
  motion_capture_yaml_file:=${CRAZY_SWARM_SIM}/motion_capture.yaml \
  rviz:=True gui:=True teleop:=True
```

### Terminal B — Jackal point (TF + marker)

```bash
source /opt/ros/humble/setup.bash
python3 ${CRAZY_SWARM_SIM}/jackal_point_orbit.py --ros-args -p use_sim_time:=true
```

### Terminal C — Moons demo

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH="${HOME}/crazyflie-firmware/build:${PYTHONPATH}"
python3 ${CRAZY_SWARM_SIM}/moons_demo.py --ros-args -p use_sim_time:=true
```

In RViz, add a **Marker** display on **`/jackal_point/marker`** if the Jackal sphere does not appear.

## Scripts

| File | Purpose |
|------|---------|
| `crazyflies.yaml` | Three sim robots (`cf1`–`cf3`), `initial_position`, `reference_frame: world` |
| `motion_capture.yaml` | Required by launch; ignored for pose when `mocap:=False` |
| `circle_three.py` | Simple circle: three CFs only |
| `jackal_point_orbit.py` | Publishes `jackal_point` TF + marker; `/jackal_point/start_orbit` begins the large circle |
| `moons_demo.py` | Takeoff → formation → trigger Jackal → moon motion (TF-driven) |

## License

MIT — see `LICENSE`.
# crazyswarm2-sil-moon-demo
