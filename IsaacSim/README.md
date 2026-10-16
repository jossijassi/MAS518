# Riser tracking simulation (Isaac Sim 6.0)

**TL;DR**

```bash
cd ~/MAS518/IsaacSim && ~/isaacsim/python.sh run_sim.py
```

A lidar watches a moving riser, a tracker estimates and predicts where it is, and a robot arm
follows it. Tune everything in `sim_config.py`; pick a robot with `ROBOT`, which loads
`<ROBOT_DIR>/<robot>/*.yaml` (Isaac asset, local USD or a URDF that is converted on first run).

---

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
tool_camera.py    camera on the tool link (housing model, RGB read, axis for watch mode)
pointcloud.py     pure numpy: PointCloud2 pack/unpack, LaserScan -> points, quaternions
ros2_io.py        publishes lidar, camera, TF, clock and ground truth to ROS 2 (inside Isaac Sim)
ros2/riser_estimator_node.py   ROS 2 node: point cloud -> riser center on /riser/position
tests/test_offline_pipeline.py offline check of the cloud -> estimate chain (no Isaac Sim / ROS)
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
| `ARM_MODE` | `home` (hold home pose), `test` (swing joint 1), `track` (follow the riser), `watch` (aim the camera) |
| `TOOL_Z`, `STANDOFF`, `TOOL_AIM`, `LEAD_SEC` | tool height, distance from riser surface, tool axis direction, how far ahead on the prediction to aim |
| `ARM_MODE = "watch"`, `WATCH_POS`, `WATCH_LOOK` | hold the tool camera at a point, looking at another |
| `CAM_*` | tool camera mount, resolution, rate, field of view, viewer window |
| `ROS2_ENABLE`, `ROS_*` | publish to ROS 2, frame and topic names |
| `IK_LAMBDA`, `IK_W_ROT`, `IK_K_POSTURE` | IK damping, orientation weight, nullspace pull toward home |
| `TRAIL_SEC`, `PRED_SEC`, `GATE_R` | tracker history, prediction horizon, candidate gate |
| `LIDAR_ROTATING_VIEW`, `DBG` | show rotating sweep instead of full scan; print status once per second |

## Robots

Each robot lives in its own folder under `ROBOT_DIR` (set in `robots.py`). `ROBOT = "KR210"` in
`sim_config.py` picks the folder by name or case-insensitive prefix, so `KR210` matches
`KR210_R3100_Ultra_CAD/`. The folder holds one YAML and, for URDF robots, the URDF and its meshes:

```
RobotArms/KR210_R3100_Ultra_CAD/
├── kr210.yaml          robot properties (below)
├── robot.urdf          optional, e.g. from onshape-to-robot or sw2urdf
├── meshes/             referenced by the URDF
└── usd/                generated by the URDF importer on first run (gitignored)
```

```yaml
name: kr210
usd: /Isaac/Robots_Multiphysics/Kuka/KR210_L150/kr210_l150.usda   # Isaac asset, local .usd, or robot.urdf in this folder
urdf:                             # only used when usd is a .urdf
  fixed_base: true
  convex_decomp: false
root_prim: ""                     # sub-prim with the articulation root; "" = reference root
tool_link: tool0                  # flange link name in the USD
home_deg: [0, -90, 90, 0, 90, 0]  # [deg] start pose, dof order
control:
  kp: 1.0e+7                      # drive stiffness (write 1.0e+7, not 1e7)
  kd: 1.0e+6                      # drive damping, ~kp/10
  max_tool_vel: 2.0               # [m/s]
  max_joint_vel_deg: [105, 107, 114, 179, 172, 219]   # [deg/s] dof order
task:
  reach: 3.1                      # [m]
  standoff: 0.5                   # [m]
  tool_axis: [0, 0, 1]            # tool-frame axis aligned with TOOL_AIM
```

"dof order" lists need one value per movable joint, in the order `dof_names` prints at startup.

### URDF import

Isaac Sim only loads USD, but when `usd:` ends in `.urdf` the Isaac Sim 6 URDF importer
(`URDFImporter` from `isaacsim.asset.importer.urdf`) converts it into `usd/` on first run and
re-converts when the URDF is newer. `prepare_articulation` then adds the articulation root and
position drives with the YAML gains. After the first import check the printed `dof_names` and
link names and update `home_deg`, `max_joint_vel_deg` and `tool_link` to match. Fixed joints are
merged, so a flange attached with a fixed joint ends up inside its parent link.

Getting a URDF: `sw2urdf` (SolidWorks add-in) or `onshape-to-robot` (name the revolute mates
`dof_<name>` in Onshape). Export in meters.

## ROS 2

With `ROS2_ENABLE = True` the simulation publishes its sensors, and the riser center is estimated
by a separate ROS 2 node, the same way it would run on the real rig:

```
Isaac Sim (run_sim.py)                         riser_estimator_node.py
  /lidar/points  PointCloud2, frame lidar  ──►   tf2: lidar -> well_center
  /tf_static     well_center -> lidar            RiserTracker (mask, clusters, circle fit, Kalman)
  /tf            well_center -> tool_camera ──►  /riser/position        PointStamped (well_center)
  /tool_camera/image_raw, camera_info            /riser/velocity        Vector3Stamped
  /clock, /riser/ground_truth (evaluation only)  /riser/predicted_path  Path
                                                 /riser/status          String (JSON diagnostics)
```

Terminal 1 (simulation). Isaac Sim 6 on Ubuntu 24.04 uses ROS 2 Jazzy. Either source the system
install, or use the libraries bundled with Isaac Sim:

```bash
source /opt/ros/jazzy/setup.bash          # or, without a system install:
# export ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:~/isaacsim/exts/isaacsim.ros2.core/jazzy/lib
cd ~/MAS518/IsaacSim && ~/isaacsim/python.sh run_sim.py
```

The ROS variables must be set before Isaac Sim starts; enabling the bridge inside a running app
without them lets `rclpy` import while the bridge libraries fail to load.

Terminal 2 (estimator):

```bash
source /opt/ros/jazzy/setup.bash
cd ~/MAS518/IsaacSim && python3 ros2/riser_estimator_node.py --ros-args -p use_sim_time:=true
ros2 topic echo /riser/position            # terminal 3; compare with /riser/ground_truth
```

Node parameters: `input_topic`, `input_type` (`pointcloud` or `laserscan`, the real RPLIDAR driver
publishes `LaserScan` on `/scan`), `target_frame`, `riser_radius`, `gate_r`, `pred_sec`, `max_rms`,
`min_pts`, `sigma_jerk`, `z_min`/`z_max` (height band, for a 3D lidar). On the real rig, publish the
lidar mount with `ros2 run tf2_ros static_transform_publisher` instead of the simulation's `/tf_static`.

`python3 tests/test_offline_pipeline.py` checks the cloud -> estimate chain with a synthetic lidar
and needs only numpy.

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
- **`home_deg has 6 values, robot has N dofs`** – the YAML does not match the loaded model; check
  that `usd:` points at the right file and fix the dof-order lists.
- **`URDFCreateImportConfig` not registered** – that is the old (≤4.5) importer API; this project
  uses `URDFImporter`, see *URDF import*. Delete `usd/` to force a fresh import.
- **Tracker locks on something static** – it needs ~3 s to learn the background; after that only
  moving points are considered. Check `pts_moving` and `chords` in the debug output.
- **`NameError: stage`** when editing – anything that touches the stage must run after
  `scene.build()`; put helpers in `assets.py`, not in `sim_config.py`.
