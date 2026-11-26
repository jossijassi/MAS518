"""Imports a URDF with the Isaac Sim 6 importer and shows it on a ground plane.
Use it to check that a robot folder works before pointing sim_config.ROBOT at it."""
import os
import numpy as np
from isaacsim import SimulationApp

ROBOT_FOLDER = "/home/pc/MAS518/CAD/RobotArms/MAS514"   # folder with the .urdf and its meshes
WIGGLE       = True                                       # move all joints with a slow sine
WIGGLE_DEG   = 30.0

app = SimulationApp({"headless": False})

from isaacsim.core.api import World
from isaacsim.core.api.robots import Robot
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.utils.stage import add_reference_to_stage
from pxr import Usd, UsdPhysics
import robots as R                                         # same urdf_to_usd + prepare_articulation as the sim

urdf = [f for f in os.listdir(ROBOT_FOLDER) if f.endswith(".urdf")]
assert len(urdf) == 1, f"expected one .urdf in {ROBOT_FOLDER}, found {urdf}"
usd_path = R.urdf_to_usd(os.path.join(ROBOT_FOLDER, urdf[0]))

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
stage = world.stage
add_reference_to_stage(usd_path, "/World/robot")
R.prepare_articulation(stage, "/World/robot", kp=1e4, kd=1e3)
robot = world.scene.add(Robot(prim_path="/World/robot", name="robot"))

print("prims:")
for p in Usd.PrimRange(stage.GetPrimAtPath("/World/robot")):
    tag = " [joint]" if p.IsA(UsdPhysics.Joint) else ""
    print("  ", p.GetPath(), tag)

world.reset()
robot.initialize()
print("dof_names:", list(robot.dof_names))

t = 0.0
while app.is_running():
    world.step(render=True)
    if WIGGLE and world.is_playing():
        t += world.get_physics_dt()
        q = np.deg2rad(WIGGLE_DEG) * np.sin(2 * np.pi * 0.2 * t) * np.ones(robot.num_dof)
        robot.apply_action(ArticulationAction(joint_positions=q))
app.close()