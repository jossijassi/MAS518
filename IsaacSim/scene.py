"""Builds the stage: ground, lights, rig frame, well center, lidar, robot arm, riser stack.
Returns the World and a context object holding everything the other modules need."""
from types import SimpleNamespace
import numpy as np
import omni.usd
from pxr import UsdGeom, Usd, Gf, UsdPhysics
from isaacsim.core.api import World
from isaacsim.core.api.robots import Robot
from isaacsim.sensors.experimental.rtx import Lidar, SUPPORTED_LIDAR_CONFIGS

import sim_config as C
import assets as A
from robots import RobotSpec, prepare_articulation


def build():
    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()
    stage = omni.usd.get_context().get_stage()
    A.add_default_lighting(stage)

    # reference frames: /World/Rig = platform (static equipment, sensors), /World/Riser = moving riser
    A.make_frame(stage, "/World/Rig")
    A.make_frame(stage, "/World/Riser")

    # ---- static equipment ----
    well_usd = A.stl_to_usd(C.WELL_STL)
    A.place_usd(stage, well_usd, "/World/Rig/WellCenter", translate=(0.0, 0.0, C.WELL_Z0))
    A.make_double_sided(stage, "/World/Rig/WellCenter")

    # ---- lidar ----
    cfgs = [c for c in SUPPORTED_LIDAR_CONFIGS if "S2E" in c.upper() or "RPLIDAR" in c.upper()]
    if not cfgs:
        raise RuntimeError("no RPLIDAR S2E config found in SUPPORTED_LIDAR_CONFIGS")
    A.make_frame(stage, "/World/Rig/LidarMount", translate=C.LIDAR_POS, rot_xyz_deg=C.LIDAR_ROT)
    lidar = Lidar.create(path=C.LIDAR_PATH, config=cfgs[0],
                         attributes={"omni:sensor:Core:scanRateBaseHz": C.SCAN_HZ})
    lidar_prim = stage.GetPrimAtPath(C.LIDAR_PATH)
    for prim in Usd.PrimRange(lidar_prim):                  # keep the lidar model from falling
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(prim).GetKinematicEnabledAttr().Set(True)

    # ---- robot arm ----
    spec = RobotSpec.load(C.ROBOT)
    A.make_frame(stage, "/World/Rig/ArmMount", translate=C.ARM_POS, rot_xyz_deg=C.ARM_ROT)
    A.place_usd(stage, spec.usd_path(), "/World/Rig/ArmMount/robot")
    arm_root = "/World/Rig/ArmMount/robot" + spec.root_prim
    tool_path = f"{arm_root}/{spec.tool_link}"
    prepare_articulation(stage, arm_root,
                         kp=spec.control.get("kp", 1e6), kd=spec.control.get("kd", 1e5))
    arm = world.scene.add(Robot(prim_path=arm_root, name=spec.name))

    # ---- riser stack ----
    riser_usd = A.stl_to_usd(C.RISER_STL)
    for i in range(C.N_RISER_PARTS):
        fp = f"/World/Riser/part_{i}"
        A.make_frame(stage, fp, translate=(0, 0, C.RISER_Z0 + C.RISER_PART_H * i), rot_xyz_deg=C.RISER_PART_ROT)
        A.place_usd(stage, riser_usd, f"{fp}/geom", scale=C.STL_SCALE)
    A.make_double_sided(stage, "/World/Riser")

    riser_radius = C.RISER_RADIUS
    if riser_radius is None:
        mn, mx = A.bbox_of(stage, "/World/Riser")
        riser_radius = float(np.mean([mx[0] - mn[0], mx[1] - mn[1]]) / 2)
        print(f"riser radius from bbox: {riser_radius:.3f} m")

    if C.TRANSLUCENT:
        # hide the stack; the sensor only needs a thin band at its scan height (follows the riser)
        for i in range(C.N_RISER_PARTS):
            A.hide_prim(stage, f"/World/Riser/part_{i}")
        band = A.make_tube(stage, "/World/Riser/ScanBand", r_outer=riser_radius,
                           r_inner=riser_radius - C.BAND_WALL, height=C.BAND_HEIGHT)
        UsdGeom.XformCommonAPI(band).SetTranslate(Gf.Vec3d(0, 0, C.LIDAR_POS[2]))

    A.print_bbox(stage, "/World/Rig/WellCenter")
    A.print_bbox(stage, "/World/Riser")

    ctx = SimpleNamespace(stage=stage, lidar=lidar, lidar_prim=lidar_prim, arm=arm, spec=spec,
                          arm_root=arm_root, tool_path=tool_path, riser_radius=riser_radius)
    return world, ctx
