"""Builds the stage: ground, lights, reference frames, well center, lidar, robot arm, shelf with
clamps, riser stack.

build() returns the World and a context object (ctx) holding what the other modules need.
Everything here only creates USD prims - it must run before world.reset(), which is when PhysX
reads the stage and the simulation becomes live.

Coordinate frames (world origin = well center at deck level, Z up, meters)
    /World/Rig       the platform: static equipment and sensors (never moves)
    /World/Riser     the riser stack; its translate = (dx, dy, dz) from the well center
    /World/RiserXY   follows the riser in x and y only; carries the scan band at lidar height

Placement rule: a model is always referenced into a child called "geom" of a frame, and the pose
is set on the frame. Setting a pose directly on a referenced prim fails silently (see assets.place_usd)."""
from types import SimpleNamespace
import numpy as np
import omni.usd
from pxr import UsdGeom, Usd, Gf, UsdPhysics
from isaacsim.core.api import World
from isaacsim.core.api.robots import Robot
from isaacsim.sensors.experimental.rtx import Lidar, SUPPORTED_LIDAR_CONFIGS
from cables import add_cables

import sim_config as config
import assets
from robots import RobotSpec, prepare_articulation


# ---------------------------------------------------------------------------- pieces of the scene
def add_static_model(stage, stl_path, prim_path, translate=(0, 0, 0), rot_xyz_deg=(0, 0, 0)):
    """A model that never moves (well center): a frame with the pose, the model as its child,
    exact collision mesh."""
    assets.make_frame(stage,
                      prim_path,
                      translate=translate,
                      rot_xyz_deg=rot_xyz_deg)
    usd_path = assets.stl_to_usd(stl_path)
    assets.place_usd(stage,
                     usd_path,
                     f"{prim_path}/geom")
    assets.make_double_sided(stage, prim_path)
    assets.add_collision(stage, prim_path)
    return prim_path


def add_shelf_with_clamps(stage):
    """The shelf (static, exact collision) and one clamp per slot in CLAMP_SLOTS.
    The clamps are children of the shelf frame, so slot positions are relative to the shelf and
    follow SHELF_POS / SHELF_ROT. Each clamp is a dynamic rigid body (has mass, can be lifted).
    Returns the list of clamp prim paths."""
    shelf_frame = "/World/Rig/Shelf"
    assets.make_frame(stage,
                      shelf_frame,
                      translate=config.SHELF_POS,
                      rot_xyz_deg=config.SHELF_ROT)

    shelf_usd = assets.stl_to_usd(config.SHELF_STL)
    assets.place_usd(stage,
                     shelf_usd,
                     f"{shelf_frame}/geom")
    assets.make_double_sided(stage, f"{shelf_frame}/geom")
    assets.add_collision(stage, f"{shelf_frame}/geom")

    clamp_usd = assets.stl_to_usd(config.CLAMP_STL)
    clamp_paths = []
    for slot_index, slot_offset in enumerate(config.CLAMP_SLOTS):
        clamp_frame = f"{shelf_frame}/clamp_{slot_index}"
        assets.make_frame(stage,
                          clamp_frame,
                          translate=slot_offset,                  # relative to the shelf frame
                          rot_xyz_deg=config.CLAMP_ROT,
                          scale=config.CLAMP_SCALE)
        assets.place_usd(stage,
                         clamp_usd,
                         f"{clamp_frame}/geom",
                         scale=config.CLAMP_SCALE)
        assets.make_double_sided(stage, clamp_frame)
        assets.set_color(stage, clamp_frame, config.CLAMP_COLOR)
        assets.add_collision(stage, clamp_frame, approximation="convexDecomposition")   # keeps the jaw gap open
        assets.make_dynamic(stage, clamp_frame, mass=config.CLAMP_MASS)
        clamp_paths.append(clamp_frame)

    print(f"  {len(clamp_paths)} clamps on the shelf")
    return clamp_paths


def add_lidar(stage):
    """The RPLIDAR S2E on its mount. Returns the Lidar object and the sensor prim."""
    matching_configs = [name for name in SUPPORTED_LIDAR_CONFIGS
                        if "S2E" in name.upper() or "RPLIDAR" in name.upper()]
    if not matching_configs:
        raise RuntimeError("no RPLIDAR S2E config found in SUPPORTED_LIDAR_CONFIGS")

    assets.make_frame(stage,
                      "/World/Rig/LidarMount",
                      translate=config.LIDAR_POS,
                      rot_xyz_deg=config.LIDAR_ROT)

    lidar = Lidar.create(path=config.LIDAR_PATH,
                         config=matching_configs[0],
                         attributes={"omni:sensor:Core:scanRateBaseHz": config.SCAN_HZ})

    # the sensor asset contains a rigid body; make it kinematic so gravity does not pull it down
    lidar_prim = stage.GetPrimAtPath(config.LIDAR_PATH)
    for prim in Usd.PrimRange(lidar_prim):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(prim).GetKinematicEnabledAttr().Set(True)
    return lidar, lidar_prim

def find_link_prim(stage, robot_root_path, link_name):
    """Path of the prim named `link_name` somewhere under the robot. The URDF importer decides the
    nesting (here Geometry/Base1/Base2/.../TA_T), so we search instead of assuming a fixed path."""
    root = stage.GetPrimAtPath(robot_root_path)
    matches = [prim.GetPath().pathString for prim in Usd.PrimRange(root) if prim.GetName() == link_name]
    if not matches:
        raise ValueError(f"link '{link_name}' not found under {robot_root_path}")
    if len(matches) > 1:
        print(f"  note: several prims named {link_name}, using {matches[0]}: {matches}")
    print(f"  tool link: {matches[0]}")
    return matches[0]

def add_robot(stage, world):
    """The arm from its robot folder (YAML + model), on the arm mount.
    Returns (Robot object, robot spec, articulation root path, tool link path)."""
    spec = RobotSpec.load(config.ROBOT)

    assets.make_frame(stage,
                      "/World/Rig/ArmMount",
                      translate=config.ARM_POS,
                      rot_xyz_deg=config.ARM_ROT)

    assets.place_usd(stage,
                     spec.usd_path(),
                     "/World/Rig/ArmMount/robot")

    articulation_root_path = "/World/Rig/ArmMount/robot" + spec.root_prim
    tool_link_path = find_link_prim(stage, articulation_root_path, spec.tool_link)

    # one articulation root and a position drive on every joint, with the gains from the YAML
    prepare_articulation(stage,
                         articulation_root_path,
                         kp=spec.control.get("kp", 1e6),
                         kd=spec.control.get("kd", 1e5))

    robot = world.scene.add(Robot(prim_path=articulation_root_path, name=spec.name))
    return robot, spec, articulation_root_path, tool_link_path


def add_riser_part(stage, riser_usd, part_index):
    """Places riser part number part_index on the stack. Used at build time and by RiserMotion
    when it adds parts on top while the riser is lowered."""
    part_frame = f"/World/Riser/part_{part_index}"

    assets.make_frame(stage,
                      part_frame,
                      translate=(0, 0, config.RISER_Z0 + config.RISER_PART_H * part_index),
                      rot_xyz_deg=config.RISER_PART_ROT)

    assets.place_usd(stage,
                     riser_usd,
                     f"{part_frame}/geom",
                     scale=config.STL_SCALE)

    assets.make_double_sided(stage, part_frame)
    assets.add_collision(stage, part_frame, approximation="convexHull")

    if config.TRANSLUCENT:
        assets.hide_prim(stage, part_frame)
    return part_frame


def add_scan_band(stage, riser_radius):
    """A thin hollow tube at the lidar's height, following the riser in xy only.
    Used when the real riser is hidden (TRANSLUCENT) so the sensor still sees a pipe."""
    band = assets.make_tube(stage,
                            "/World/RiserXY/ScanBand",
                            r_outer=riser_radius,
                            r_inner=riser_radius - config.BAND_WALL,
                            height=config.BAND_HEIGHT)
    UsdGeom.XformCommonAPI(band).SetTranslate(Gf.Vec3d(0, 0, config.LIDAR_POS[2]))
    return band


# ---------------------------------------------------------------------------- the whole scene
def build():
    """Creates everything and returns (world, ctx)."""
    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()
    stage = omni.usd.get_context().get_stage()
    assets.add_default_lighting(stage)

    # reference frames
    assets.make_frame(stage, "/World/Rig")
    assets.make_frame(stage, "/World/Riser")
    assets.make_frame(stage, "/World/RiserXY")

    # platform: static equipment, sensors, the arm
    add_static_model(stage,
                     config.WELL_STL,
                     "/World/Rig/WellCenter",
                     translate=(0.0, 0.0, config.WELL_Z0))
    clamp_paths = add_shelf_with_clamps(stage)
    lidar, lidar_prim = add_lidar(stage)
    robot, spec, articulation_root_path, tool_link_path = add_robot(stage, world)

    # riser stack: N_RISER_START parts now, more are added while lowering
    riser_usd = assets.stl_to_usd(config.RISER_STL)
    for part_index in range(config.N_RISER_START):
        add_riser_part(stage, riser_usd, part_index)
    # the whole stack is moved by us every frame -> kinematic rigid body on the root
    assets.add_collision(stage, "/World/Riser", approximation="convexHull", kinematic=True)

    riser_radius = config.RISER_RADIUS
    if riser_radius is None:
        min_corner, max_corner = assets.bbox_of(stage, "/World/Riser")
        riser_radius = float(np.mean([max_corner[0] - min_corner[0], max_corner[1] - min_corner[1]]) / 2)
        print(f"riser radius from bbox: {riser_radius:.3f} m")

    if config.TRANSLUCENT:
        add_scan_band(stage, riser_radius)

    # sizes and placement check - compare with what you expect from the CAD
    assets.print_bbox(stage, "/World/Rig/WellCenter")
    assets.print_bbox(stage, "/World/Rig/Shelf/geom")
    assets.print_bbox(stage, "/World/Rig/Shelf/clamp_0")
    assets.print_bbox(stage, "/World/Riser")

    cables = add_cables(stage) if config.CABLE_ENABLE else []
    ctx = SimpleNamespace(stage=stage,
                          lidar=lidar,
                          lidar_prim=lidar_prim,
                          arm=robot,
                          spec=spec,
                          cables = cables,
                          arm_root=articulation_root_path,
                          tool_path=tool_link_path,
                          riser_radius=riser_radius,
                          clamp_paths=clamp_paths,
                          add_riser_part=lambda part_index: add_riser_part(stage, riser_usd, part_index))
    return world, ctx