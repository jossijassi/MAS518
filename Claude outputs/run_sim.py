"""Entry point: builds the scene, then runs the sense -> track -> move -> draw loop.
Run from the project folder:  ~/isaacsim/python.sh run_sim.py
All settings live in sim_config.py; robot-specific values in <ROBOT_DIR>/<robot>/*.yaml.

The arm is driven by one call per frame: arm.move_tooltip_to((x, y, z)). Where that point comes
from is decided by TOOLTIP_SOURCE in sim_config:
    "fixed"   TOOLTIP_TARGET
    "riser"   STANDOFF outside the tracked riser, at TOOL_Z
    "none"    the arm stays in its home pose"""
from isaacsim import SimulationApp


def screen_size():
    """Width and height of the primary screen in pixels, from the X server. Falls back to 1920x1080."""
    import subprocess
    try:
        output = subprocess.check_output(["xdpyinfo"], text=True)
        for line in output.splitlines():
            if "dimensions:" in line:
                width, height = line.split()[1].split("x")
                return int(width), int(height)
    except Exception:
        pass
    return 1920, 1080


screen_width, screen_height = screen_size()
app = SimulationApp({"headless": False,
                     "window_width": screen_width,
                     "window_height": screen_height - 80})     # leave room for the title bar and panel

from types import SimpleNamespace
import numpy as np
import omni.kit.app
import omni.timeline

extension_manager = omni.kit.app.get_app().get_extension_manager()
extension_manager.set_extension_enabled_immediate("isaacsim.sensors.rtx.nodes", True)
extension_manager.set_extension_enabled_immediate("omni.physx.ui", True)       # Create/Add > Physics menus

import sim_config as config
import scene
from riser_motion import RiserMotion
from lidar_io import LidarReader
from riser_tracker import RiserTracker
from arm_mover import ArmMover
from clamps import ClampInventory
from cameras import make_tool_camera, make_rig_camera, dock_camera_windows
from viz import Drawer
from plots import LivePlots, RiserXYPlot
from ros_bridge import RosJointBridge
from riser_estimate_logger import RiserEstimateLogger

# ---------------- build the scene and the modules ----------------
world, ctx = scene.build()
riser = RiserMotion(ctx.stage, add_part_fn=ctx.add_riser_part)       # "nature": moves the riser (ground truth)
lidar = LidarReader(ctx.lidar)                                         # sensor
tracker = RiserTracker(ctx.riser_radius, init_xy=(0.0, 0.0), gate_r=config.GATE_R,
                       trail_sec=config.TRAIL_SEC, pred_sec=config.PRED_SEC)   # estimator
arm = ArmMover(ctx, world)                                             # moves the tooltip to a point
clamps = ClampInventory(ctx.stage, ctx.clamp_paths)                    # which clamp is where
drawer = Drawer(ctx.riser_radius)

tool_camera = make_tool_camera(ctx) if config.TOOL_CAM_ENABLE else None     # before world.reset()
rig_camera = make_rig_camera(ctx) if config.RIG_CAM_ENABLE else None

plots = LivePlots([("tool_err [cm]", 0, 50), ("track_err [cm]", 0, 10)],
                  csv_path=config.PLOTS_CSV) if config.PLOTS_ENABLE else None
riser_xy_plot = RiserXYPlot(ctx.riser_radius, range_m=config.XY_PLOT_RANGE) if config.XY_PLOT_ENABLE else None
print(f"riser radius: {ctx.riser_radius:.3f} m")

# ---------------- start physics ----------------
world.reset()
omni.timeline.get_timeline_interface().play()
arm.initialize()                        # needs physics running
ros = RosJointBridge(ctx.spec.name, ctx.arm.dof_names) if config.ROS_ENABLE else None
estimate_logger = RiserEstimateLogger(ros, riser) if ros else None   # logs /riser/position against the ground truth
clamps.initialize()
if tool_camera:
    tool_camera.initialize(config.TOOL_CAM_HFOV, config.TOOL_CAM_WINDOW)
if rig_camera:
    rig_camera.initialize(config.RIG_CAM_HFOV, config.RIG_CAM_WINDOW)
dock_camera_windows([title for title, enabled in (("ToolCam", config.TOOL_CAM_WINDOW),
                                                  ("RigCam", config.RIG_CAM_WINDOW)) if enabled])
dt = world.get_physics_dt()


def tooltip_target(estimate_xy, riser_radius):
    """Where the tooltip should be this frame, or None to leave the arm alone."""
    if config.ARM_SOURCE == "fixed":
        return np.asarray(config.TOOLTIP_TARGET, dtype=float)
    if config.ARM_SOURCE == "riser" and estimate_xy is not None:
        toward_base = np.asarray(config.ARM_POS[:2], dtype=float) - estimate_xy
        toward_base /= np.linalg.norm(toward_base) + 1e-9
        xy = estimate_xy + toward_base * (riser_radius + config.STANDOFF)
        return np.array([xy[0], xy[1], config.TOOL_Z])
    return None


# ---------------- main loop ----------------
estimate_xy = None                      # tracker's riser position, propagated to the current time
tool_track = []                         # (t, x, y, z) of the tooltip, for drawing
frame = 0
while app.is_running():
    world.step(render=True)
    frame += 1
    t = world.current_time

    # 1. nature
    truth_xy = riser.update(t)          # ground truth: only for drawing and error reporting
    clamps.update()                     # carried / mounted clamps follow their carrier

    # 2. sensors
    scan = lidar.read()
    
    if scan is None:
        if frame % 60 == 0:
            print("no lidar data yet")
        continue
    if ros and scan.new:                 # one LaserScan per lidar revolution
        ros.publish_laser_scan(t, scan)
        if estimate_logger:
            estimate_logger.count_scan(scan)
    tool_image = tool_camera.read() if tool_camera else None     # HxWx3 uint8, None until the first frame
    rig_image = rig_camera.read() if rig_camera else None

    # 3. estimator: update on every new scan, read the filter state every frame
    if scan.new:
        tracker.update(t, scan.hits_world[:, :2], scan.origin[:2])
    predicted_path = tracker.predict(t)                       # None until locked, or when stale
    estimate_xy = None if predicted_path is None else predicted_path[0]


    # 4. arm: joint angles from ROS 2, or a tooltip point through the IK, depending on ARM_SOURCE
    target = None
    if ros:
        ros.spin_once()                          # receive whatever has arrived on the topics
    if config.ARM_SOURCE == "ros":
        joint_targets = ros.latest_joint_targets() if ros else None
        if joint_targets is not None:            # None until the first command message
            arm.move_joints_to(joint_targets)
    else:                                        # "fixed" / "riser" / "none"
        target = tooltip_target(estimate_xy, ctx.riser_radius)
        if target is not None:
            arm.move_tooltip_to(target)

    tooltip = arm.tooltip_position()
    tool_track.append((t, *tooltip))
    tool_track = [row for row in tool_track if row[0] > t - config.TRAIL_SEC]
    if ros:
       ros.publish_joint_states(t, arm.joint_positions(), ctx.arm.get_joint_velocities())
    tool_err = float(np.linalg.norm(target - tooltip)) if target is not None else 0.0

    # 5. drawing, plots, status line
    arm_view = SimpleNamespace(tool_track=tool_track, tool_pos=lambda: tooltip)
    arm_out = SimpleNamespace(target=target, aim=None, tool_err=tool_err, attached=False, phase=config.ARM_SOURCE)
    drawer.frame_update(t, dt, scan, tracker, truth_xy, estimate_xy, predicted_path, arm_view, arm_out, riser=riser)
    track_err_cm = np.linalg.norm(estimate_xy - truth_xy) * 100 if estimate_xy is not None else 0.0
    if plots:
        plots.update(t, {"tool_err [cm]": tool_err * 100, "track_err [cm]": track_err_cm})
    if riser_xy_plot:
       riser_xy_plot.update(estimate_xy, truth_xy)

    if config.DBG and frame % 60 == 0:
        if estimate_xy is None:
            tracker_text = f"no estimate  {tracker.stats}"
        else:
            rms = f"{tracker.last_rms * 100:.1f}" if tracker.last_rms is not None else "-"
            tracker_text = (f"true=({truth_xy[0]:+.2f},{truth_xy[1]:+.2f}) est=({estimate_xy[0]:+.2f},{estimate_xy[1]:+.2f}) "
                            f"err={track_err_cm:.1f}cm rms={rms}cm")
        q_deg = np.round(np.degrees(arm.joint_positions())).astype(int).tolist()
        arm_text = (f"arm q={q_deg} ik_ok={arm.last_success} tooltip=({tooltip[0]:+.2f},{tooltip[1]:+.2f},{tooltip[2]:+.2f}) "
                    f"tool_err={tool_err * 100:.1f}cm")
        active = riser.active
        riser_text = f"riser z={riser.z:+.2f} {riser.state}"
        if active is not None:
            riser_text += f" part{active[0]}/{active[1]} clamp@{riser.clamp_world_z(t):.2f}"
        print(f"t={t:6.1f}s | {tracker_text} | {arm_text} | {riser_text}")

if plots: plots.close()
if estimate_logger: estimate_logger.close()
if ros: ros.close()
app.close()
