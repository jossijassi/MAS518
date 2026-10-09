# Riser tracking simulation (Isaac Sim 6.0)

A 2D RTX lidar (RPLIDAR S2E) on a platform watches a moving riser. A tracker finds the riser
in the scan, estimates and predicts its position, and a robot arm follows it with its tool at a
fixed standoff. Everything runs as a standalone Python script in Isaac Sim.

```
lidar (S2E)  →  tracker (circle fit + Kalman)  →  prediction  →  arm IK  →  robot
                        ↑ ground truth is never used by the tracker or the arm; only for plots
```

## Requirements

- Isaac Sim 6.0.x installed in `~/isaacsim` (any location works; adjust the path in the run command)
- NVIDIA driver working (`nvidia-smi` shows the GPU) – RTX sensors need ray tracing
- Model files (`Riser.stl`, `WellCenter.stl`) in the folder named by `MODEL_DIR` in `sim_config.py`
- One robot folder under `ROBOT_DIR` (see *Robots* below)

## Running

```bash
cd ~/MAS518/IsaacSim
~/isaacsim/python.sh run_sim.py
```

Optional alias in `~/.bashrc` so it becomes `isaacpy run_sim.py`:

```bash
alias isaacpy='~/isaacsim/python.sh'
```

STL files are converted to USD on first use (written next to the STL) and reused afterwards.
Delete the `.usd` or re-export the STL to force a new conversion.

## Project layout

```
run_sim.py        entry point: builds the scene and runs the sense → track → control → draw loop
sim_config.py     ALL tunable constants (positions, speeds, modes, visualization flags)
scene.py          builds the stage: ground, lights, rig, well center, lidar, arm, riser stack
assets.py         STL→USD conversion, frames, references, bounding boxes, visibility, tube mesh, lights
riser_motion.py   how the riser moves: sum of random sinusoids, bounded by R_MAX ("nature")
lidar_io.py       reads the RTX lidar each frame, FOV filter, world-frame hits
riser_tracker.py  pure numpy: background mask, clustering, circle fit, Kalman filter, prediction
arm_control.py    arm modes and damped-least-squares IK (Jacobian from PhysX)
viz.py            everything drawn with debug_draw (beams, ghost riser, trails, targets)
robots.py         robot registry: loads <ROBOT_DIR>/<robot>/*.yaml, URDF import, drive setup
```

`riser_tracker.py` has no Isaac Sim dependency and can be reused unchanged in a ROS 2 node.

## Coordinate frames

World origin = well center at deck level, Z up, meters.

```
/World/Rig          platform: static equipment and sensors (WellCenter, LidarMount, ArmMount)
/World/Riser        the riser; its translate is the riser offset from well center
```

The lidar is mounted at `LIDAR_POS` with yaw `LIDAR_ROT` so its +x points at the well center.
The arm base is at `ARM_POS` / `ARM_ROT`. Both are set in `sim_config.py`.

## Key settings (`sim_config.py`)

| Setting | Meaning |
|---|---|
| `MODEL_DIR`, `RISER_STL`, `WELL_STL` | where the STL models are |
| `N_RISER_PARTS`, `RISER_PART_H`, `RISER_Z0`, `RISER_RADIUS` | riser stack geometry; radius is used by the tracker |
| `TRANSLUCENT` | hide the riser stack in the viewport; the sensor still sees a thin band at scan height |
| `R_MAX`, `T_MIN`, `T_MAX`, `SEED` | riser motion: max offset, periods, random seed |
| `LIDAR_POS`, `LIDAR_ROT`, `FOV_DEG` | lidar mount and simulated field of view |
| `ROBOT`, `ARM_POS`, `ARM_ROT` | which robot folder to load, and where the base stands |
| `ARM_MODE` | `home` (hold home pose), `test` (swing joint 1), `track` (follow the riser) |
| `TOOL_Z`, `STANDOFF`, `TOOL_AIM`, `USE_PRED` | tool height, distance from riser surface, tool axis direction, follow prediction or estimate |
| `IK_LAMBDA`, `IK_W_ROT`, `IK_K_POSTURE` | IK damping, orientation weight, nullspace pull toward home |
| `TRAIL_SEC`, `PRED_SEC`, `GATE_R` | tracker history, prediction horizon, candidate gate |
| `LIDAR_ROTATING_VIEW`, `DBG` | show rotating sweep instead of full scan; print status once per second |

## Robots

Each robot lives in its own folder under `ROBOT_DIR` (set in `robots.py`), e.g.
`/home/pc/MAS518/CAD/RobotArms/KR210/`, containing one YAML:

```yaml
name: kr210
usd: /Isaac/Robots_Multiphysics/Kuka/KR210_L150/kr210_l150.usda   # Isaac asset, absolute path, or robot.urdf (relative = in this folder)
tool_link: tool0
home_deg: [0, -90, 90, 0, 90, 0]
control:
  kp: 1.0e+6
  kd: 1.0e+5
  max_tool_vel: 1.0                                   # [m/s] how fast the tool may move
  max_joint_vel_deg: [105, 107, 114, 179, 172, 219]   # [deg/s] per joint
task:
  reach: 3.1
  tool_axis: [0, 0, 1]                                # tool-frame axis that should point along TOOL_AIM
```

`ROBOT = "KR210"` in `sim_config.py` matches the folder by name or case-insensitive prefix.
A URDF exported from Onshape (`onshape-to-robot`) is imported to USD automatically when
`usd:` ends in `.urdf`; `prepare_articulation` adds the articulation root and position drives.

## Visualization legend

| Color | Meaning |
|---|---|
| white / red→green beams | lidar rays; colored where they hit, red near, green far |
| red ring + vertical lines | ghost riser drawn from ground truth (when `TRANSLUCENT`) |
| blue trail + big blue dot | tracker estimate history and current estimate |
| small white dot | ground truth riser center |
| yellow line | predicted riser path for the next `PRED_SEC` |
| green trail | where the tool has been |
| orange path + dot | target path and current tool target; thin orange line = tool → target |

## Console output (`DBG = True`)

```
t=  12.0s  true=(+0.31,-0.42)  est=(+0.30,-0.41)  err=1.4 cm  rms=0.8 cm  tool_err=3.2 cm  {...}
```

`err` = tracker error vs ground truth, `rms` = circle-fit residual, `tool_err` = tool distance to
target. `{...}` is the tracker's diagnostics (points in/moving, clusters, rejection reasons).

## Common problems

- **`nvidia-smi` fails / no CUDA device** – driver and kernel are out of sync after an update.
  Reboot; if it persists, install `linux-modules-nvidia-<ver>-open-generic-hwe-24.04` and reboot.
- **"mount/reach mismatch" at startup** – the riser's travel (`R_MAX`) is outside the arm's reach
  from `ARM_POS`. Reduce `R_MAX`, move the base, or use a longer arm.
- **Arm sags or lags** – drive gains too low for the arm's mass; raise `kp`/`kd` in the robot YAML.
- **Tracker locks on something static** – it needs ~3 s to learn the background; after that only
  moving points are considered. Check `pts_moving` and `chords` in the debug output.
- **`NameError: stage`** when editing – anything that touches the stage must run after
  `scene.build()`; put helpers in `assets.py`, not in `sim_config.py`.
