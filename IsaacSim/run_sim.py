"""Entry point: builds the scene, then runs the sense -> track -> control -> draw loop.
Run from the project folder:  ~/isaacsim/python.sh run_sim.py
All settings live in sim_config.py; robot-specific values in <ROBOT_DIR>/<robot>/*.yaml."""
from isaacsim import SimulationApp
app = SimulationApp({"headless": False})

import numpy as np
import omni.kit.app
import omni.timeline

ext_mgr = omni.kit.app.get_app().get_extension_manager()
ext_mgr.set_extension_enabled_immediate("isaacsim.sensors.rtx.nodes", True)
ext_mgr.set_extension_enabled_immediate("omni.physx.ui", True)          # Create/Add > Physics menus

import sim_config as C
if C.ROS2_ENABLE:                       # must be enabled before rclpy is imported
    ext_mgr.set_extension_enabled_immediate("isaacsim.ros2.bridge", True)

import scene
from riser_motion import RiserMotion
from lidar_io import LidarReader
from riser_tracker import RiserTracker
from arm_control import ArmController
from viz import Drawer
from tool_camera import ToolCamera

# ---------------- build ----------------
world, ctx = scene.build()
riser = RiserMotion(ctx.stage)
lidar = LidarReader(ctx.lidar)
tracker = RiserTracker(ctx.riser_radius, init_xy=(0.0, 0.0), gate_r=C.GATE_R,
                       trail_sec=C.TRAIL_SEC, pred_sec=C.PRED_SEC)
arm = ArmController(ctx, world)
drawer = Drawer(ctx.riser_radius)
cam = ToolCamera(ctx) if C.CAM_ENABLE else None     # before world.reset(): creates the prims
if cam:
    arm.watch_axis = cam.axis_in_tool()             # watch mode aims the camera, not the flange
    print(f"  camera axis in tool frame: {np.round(arm.watch_axis, 2)}")
print(f"riser radius: {ctx.riser_radius:.3f} m")
ros = None
if C.ROS2_ENABLE:
    from ros2_io import SimRosPublisher
    ros = SimRosPublisher(cam)

# ---------------- start ----------------
world.reset()
omni.timeline.get_timeline_interface().play()
arm.initialize()                        # must come after world.reset()
if cam:
    cam.initialize()                    # after world.reset(): starts rendering + ToolCam window
dt = world.get_physics_dt()

# ---------------- loop ----------------
est = None
frame = 0
while app.is_running():
    world.step(render=True)
    frame += 1
    t = world.current_time

    truth_xy = riser.update(t)          # ground truth - only used for drawing and error reporting
    if ros:
        ros.publish_clock(t)
        ros.publish_truth(t, truth_xy)

    scan = lidar.read()
    if scan is None:
        if frame % 60 == 0:
            print("no lidar data yet")
        continue

    if scan.new:                        # tracker runs once per new scan, not once per render frame
        if ros:
            ros.publish_scan(t, scan)
        new_est = tracker.update(t, scan.hits_world[:, :2], scan.origin[:2])
        if new_est is not None:
            est = new_est
    pred_pts = tracker.predict(t)

    arm_out = arm.step(t, est, pred_pts, mode=C.ARM_MODE)
    img = cam.read() if cam else None   # HxWx3 uint8, None until the first frame
    if ros:
        ros.publish_camera(t, img)

    drawer.frame_update(t, dt, scan, tracker, truth_xy, est, pred_pts, arm, arm_out)

    if C.DBG and frame % 60 == 0:
        te = (f"  tool_err={arm_out.tool_err*100:.1f} cm  aim_err={arm.aim_err_deg:.1f} deg"
              if arm_out.tool_err is not None else "")
        if est is None:
            print(f"t={t:6.1f}s  no estimate{te}  {tracker.stats}")
        else:
            err = np.linalg.norm(est - truth_xy)
            rms = f"{tracker.last_rms*100:.1f}" if tracker.last_rms is not None else "-"
            print(f"t={t:6.1f}s  true=({truth_xy[0]:+.2f},{truth_xy[1]:+.2f})  "
                  f"est=({est[0]:+.2f},{est[1]:+.2f})  err={err*100:.1f} cm  rms={rms} cm{te}  {tracker.stats}")

if ros:
    ros.shutdown()
app.close()
