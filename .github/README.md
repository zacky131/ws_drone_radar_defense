# Cooperative multi-drone localization of a hostile drone, with and without radar

Simulation code for cooperative bearing-only 3D localization of a small hostile UAV by a team of camera
drones, cued by a ground radar or by a patrolling drone. It runs PX4 SITL multicopters in Gazebo Harmonic,
emulates the cameras and the radar from ground truth plus a configurable error budget, fuses the bearings
into a triangulated fix with containment radii (r50 / r90 / r95) and a bias-aware (Schmidt–Kalman) track,
flies the formation in PX4 offboard mode, and shows everything live in RViz2 and a 3D web console.

![S1: radar cue, scramble and cooperative localization (web console, fast-forward)](media/s1_fastforward.gif)

*Scenario S1, fast-forward: the radar cues the team, three drones take off, point their cameras at the
target and triangulate it; the small orange region is the fused estimate, the large red ellipsoid the
radar's own error.*

## What is in here

| Package / script | Role |
|---|---|
| `drd_world` | site description, world generation, frames, containment statistics |
| `drd_target` | kinematic hostile target (straight, weave, FPV dive, orbit, hover) |
| `drd_sensors` | camera bearing and radar emulators (truth + error budget, `config/sensors.yaml`) |
| `drd_fusion` | weighted least-squares fix, iterated EKF track with out-of-sequence replay, bias consider states, range from apparent size |
| `drd_control` | PX4 offboard formation control, gimbal pointing, patrol, master failover, engagement time budget |
| `drd_viz`, `drd_web` | RViz2 markers and scoring; web console with live 3D view |
| `drd_bringup` | launch files and scenarios S1–S5 |
| `scripts/` | launch, stop, batch runs, sensor-replay Monte Carlo, analysis |
| `tests/` | equivalence test of the fusion core against the legacy nodes |

Scenarios (`drd_bringup/config/scenarios.yaml`):

| | Scenario |
|---|---|
| S1 | Radar cue and scramble |
| S2 | Radar-free patrol and dispatch |
| S3 | Co-located launch (bearings nearly parallel; radar range matters) |
| S4 | Fast FPV attack |
| S5 | Master loss and takeover |

## Requirements

- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic
- PX4-Autopilot **v1.17.0** built for SITL in `~/PX4-Autopilot` (`make px4_sitl`; the `x500_gimbal` model, airframe 4019, is used)
- `px4_msgs` (release/1.17) in a sourced workspace (the scripts look for `~/ws_offboard_control/install`)
- Micro XRCE-DDS Agent (`MicroXRCEAgent` on the PATH)
- Python 3.12 (system), `numpy`, `pyyaml`; Google Chrome for the web console; optional: QGroundControl

## Build

The scripts expect the repository at `~/ws_drone_radar_defense` (edit `scripts/env.sh` otherwise).

```bash
git clone git@github.com:zacky131/ws_drone_radar_defense.git ~/ws_drone_radar_defense
source ~/ws_drone_radar_defense/scripts/env.sh
cd ~/ws_drone_radar_defense/ros2_ws && colcon build --symlink-install
```

`scripts/env.sh` must be sourced in every shell before building or launching (it selects the system Python
and sources ROS 2, `px4_msgs` and this workspace).

## Run

**Web console (recommended):** start it, pick a scenario, press *Launch*.

```bash
~/ws_drone_radar_defense/scripts/web.sh          # http://localhost:8080 (also on the network; --local for this machine only)
```

**From the terminal:**

```bash
source ~/ws_drone_radar_defense/scripts/env.sh
~/ws_drone_radar_defense/scripts/run_sim.sh scenario:=s1               # Gazebo, RViz2, QGroundControl
~/ws_drone_radar_defense/scripts/run_sim.sh scenario:=s2 qgc:=false    # radar-free patrol, no QGC
~/ws_drone_radar_defense/scripts/run_sim.sh scenario:=s1 headless:=true record:=true seed:=5   # no windows, recorded
~/ws_drone_radar_defense/scripts/stop_sim.sh                           # clean up after a run
```

Useful launch arguments: `n:=4` (drones), `spread_deg:=120`, `target:=weave`, `gnss:=l1l5`,
`image_lock:=false`, `seed:=N`. Each recorded run is written to `logs/sim/<time>/`.

**Batches and Monte Carlo:**

```bash
/usr/bin/python3 scripts/sitl_batch.py <batch.yaml> [--only cell1,cell2] [--seeds 1-20]   # full-SITL batch
/usr/bin/python3 scripts/replay_mc.py logs/sim/<run>/record --seeds 1-200 --out logs/mc/<name>   # sensor-replay Monte Carlo
/usr/bin/python3 scripts/mc_analyze.py logs/mc/<name>                                     # coverage, ANEES, errors
```

The sensor-replay Monte Carlo re-runs the camera/radar emulators and the fusion offline on a recorded
flight with new random seeds, through the same code as the live nodes.

## Notes

- PX4 is used unmodified; `NAV_DLL_ACT=0` is set only by this launch for SITL.
- Communication with PX4 is uXRCE-DDS with `px4_msgs` (no MAVROS).
- Detections are emulated from ground truth plus the error budget; image-based detection is future work.

## Citation

This repository accompanies a manuscript in preparation (Z. Asyari and S. Y. Shin, WENS Laboratory,
Kumoh National Institute of Technology). The reference will be added on publication.
