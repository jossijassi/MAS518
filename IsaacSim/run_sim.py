"""Entry point: builds the scene, then runs the sense -> track -> control -> draw loop.
Run from the project folder:  ~/isaacsim/python.sh run_sim.py
All settings live in sim_config.py; robot-specific values in <ROBOT_DIR>/<robot>/*.yaml."""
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
from arm_control import ArmController
from clamps import ClampInventory
from mission import Mission
from cameras import make_tool_camera, make_rig_camera, dock_camera_windows
from viz import Drawer
from plots import LivePlots

# ---------------- build the scene and the modules ----------------
world, ctx = scene.build()
riser = RiserMotion(ctx.stage, add_part_fn=ctx.add_riser_part)       # "nature": moves the riser (ground truth)
lidar = LidarReader(ctx.lidar)                                         # sensor
tracker = RiserTracker(ctx.riser_radius, init_xy=(0.0, 0.0), gate_r=config.GATE_R,
                       trail_sec=config.TRAIL_SEC, pred_sec=config.PRED_SEC)   # estimator
arm = ArmController(ctx, world)                                        # controller
clamps = ClampInventory(ctx.stage, ctx.clamp_paths)                    # which clamp is where
mission = Mission(arm, clamps, riser)                                  # the task sequence
drawer = Drawer(ctx.riser_radius)

tool_camera = make_tool_camera(ctx) if config.TOOL_CAM_ENABLE else None     # before world.reset()
rig_camera = make_rig_camera(ctx) if config.RIG_CAM_ENABLE else None
if tool_camera:
    arm.set_tool_frame(tool_camera.axis_in_parent(), tool_camera.up_in_parent())   # camera = the tool's head

plots = LivePlots([("pos_err [cm]", 0, 20), ("aim_err [deg]", 0, 30), ("track_err [cm]", 0, 10)],
                  csv_path=config.PLOTS_CSV) if config.PLOTS_ENABLE else None
print(f"riser radius: {ctx.riser_radius:.3f} m")

# ---------------- start physics ----------------
world.reset()
omni.timeline.get_timeline_interface().play()
arm.initialize()                        # needs physics running
clamps.initialize()
if tool_camera:
    tool_camera.initialize(config.TOOL_CAM_HFOV, config.TOOL_CAM_WINDOW)
if rig_camera:
    rig_camera.initialize(config.RIG_CAM_HFOV, config.RIG_CAM_WINDOW)
dock_camera_windows([title for title, enabled in (("ToolCam", config.TOOL_CAM_WINDOW),
                                                  ("RigCam", config.RIG_CAM_WINDOW)) if enabled])
dt = world.get_physics_dt()

# ---------------- main loop ----------------
estimate_xy = None                      # tracker's riser position, propagated to the current time
lock_start_time = None                  # when the tracker last acquired the riser
frame = 0
while app.is_running():
    world.step(render=True)
    frame += 1
    t = world.current_time

    # 1. nature
    truth_xy = riser.update(t)          # ground truth: only for drawing, error reporting and (for now) clamp z
    clamps.update()                     # carried / mounted clamps follow their carrier

    # 2. sensor
    scan = lidar.read()
    if scan is None:
        if frame % 60 == 0:
            print("no lidar data yet")
        continue
    tool_image = tool_camera.read() if tool_camera else None     # HxWx3 uint8, None until the first frame
    rig_image = rig_camera.read() if rig_camera else None

    # 3. estimator: update on every new scan, read the filter state every frame
    if scan.new:
        tracker.update(t, scan.hits_world[:, :2], scan.origin[:2])
    predicted_path = tracker.predict(t)                       # None until locked, or when stale
    estimate_xy = None if predicted_path is None else predicted_path[0]
    if estimate_xy is None:
        lock_start_time = None
    elif lock_start_time is None:
        lock_start_time = t
    tracking_stable = lock_start_time is not None and (t - lock_start_time) >= config.TRACK_STABLE_SEC

    # 4. controller: either the mission sequence, or one of the single-purpose arm modes
    if config.ARM_MODE == "mission":
        phase = mission.step(t, estimate_xy, predicted_path, tracking_stable)
        arm.record(t)
        arm_out = SimpleNamespace(target=None, aim=None, tool_err=arm.position_error, attached=False, phase=phase)
    else:
        task = SimpleNamespace(tracking_stable=tracking_stable,
                               riser_waiting=(riser.state == riser.WAIT),
                               clamp_z=riser.clamp_world_z(t))
        arm_out = arm.step(t, estimate_xy, predicted_path, task, mode=config.ARM_MODE)
        if arm_out.attached and riser.state == riser.WAIT:
            riser.clamp_done()

    # 5. drawing, plots, status line
    drawer.frame_update(t, dt, scan, tracker, truth_xy, estimate_xy, predicted_path, arm, arm_out, riser=riser)
    track_err_cm = np.linalg.norm(estimate_xy - truth_xy) * 100 if estimate_xy is not None else 0.0
    if plots:
        plots.update(t, {"pos_err [cm]": arm.position_error * 100,
                         "aim_err [deg]": arm.aim_error_deg,
                         "track_err [cm]": track_err_cm})

    if config.DBG and frame % 60 == 0:
        if estimate_xy is None:
            tracker_text = f"no estimate  {tracker.stats}"
        else:
            rms = f"{tracker.last_rms * 100:.1f}" if tracker.last_rms is not None else "-"
            tracker_text = (f"true=({truth_xy[0]:+.2f},{truth_xy[1]:+.2f}) est=({estimate_xy[0]:+.2f},{estimate_xy[1]:+.2f}) "
                            f"err={track_err_cm:.1f}cm rms={rms}cm stable={tracking_stable}")
        q_deg = np.round(np.degrees(arm.joint_positions())).astype(int).tolist()
        arm_text = (f"arm[{arm_out.phase}] q={q_deg} ik_ok={arm.ik_converged} "
                    f"pos_err={arm.position_error * 100:.1f}cm aim_err={arm.aim_error_deg:.1f}deg on={arm.seconds_on_target:.1f}s")
        active = riser.active
        riser_text = f"riser z={riser.z:+.2f} {riser.state}"
        if active is not None:
            riser_text += f" part{active[0]}/{active[1]} clamp@{riser.clamp_world_z(t):.2f}"
        riser_text += f" clamps: shelf {len(clamps.on_shelf)} mounted {len(clamps.mounted)}"
        print(f"t={t:6.1f}s | {tracker_text} | {arm_text} | {riser_text}")

if plots:
    plots.close()
app.close()
