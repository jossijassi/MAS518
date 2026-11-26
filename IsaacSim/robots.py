"""Robot registry: one folder per arm under ROBOT_DIR with a YAML, and the model (URDF or USD).

    spec = RobotSpec.load("KR210")       folder matched by exact name or case-insensitive prefix
    spec.usd_path()                      USD to put on the stage (a URDF is imported on first use)
    write_lula_description(spec)         robot_description.yaml for Isaac's IK, generated from the URDF

Robot YAML (everything the simulation knows about the robot):
    name: kr210
    usd: kr210.urdf                      # relative = in this folder; or /Isaac/... ; or an absolute .usd
    urdf:                                # only used when usd is a .urdf
      fixed_base: true
      convex_decomp: false
    kinematics_urdf: kr210.urdf          # optional: URDF for the IK when usd is an Isaac/USD asset
    tool_link: tool0                     # link whose origin is the tooltip
    home_deg: [0, -60, 60, 0, 90, 0]     # start pose, one value per movable joint, in URDF joint order
    control:
      kp: 1.0e+7                         # drive stiffness   (write 1.0e+7, not 1e7, so YAML parses a float)
      kd: 1.0e+6                         # drive damping"""
import os
import xml.etree.ElementTree as ElementTree
import numpy as np
import yaml
from isaacsim.storage.native import get_assets_root_path
from isaacsim.core.utils.extensions import enable_extension
from pxr import Usd, UsdPhysics, PhysxSchema


ROBOT_DIR = "/home/pc/MAS518/CAD/RobotArms"


# ---------------------------------------------------------------------------- URDF -> USD
def urdf_to_usd(urdf_path, fixed_base=True, convex_decomp=False):
    """Imports a URDF with the Isaac Sim 6 URDF importer into <urdf folder>/usd/ (once, or when the
    URDF is newer). Returns the path of the generated main USD file."""
    urdf_path = os.path.abspath(urdf_path)
    output_dir = os.path.join(os.path.dirname(urdf_path), "usd")

    def newest_usd():
        if not os.path.isdir(output_dir):
            return None
        usd_files = [os.path.join(folder, name) for folder, _, names in os.walk(output_dir)
                     for name in names if name.endswith((".usd", ".usda", ".usdc"))]
        usd_files = [path for path in usd_files if os.path.getmtime(path) > os.path.getmtime(urdf_path)]
        return max(usd_files, key=os.path.getmtime) if usd_files else None

    cached = newest_usd()
    if cached:
        print("using existing", cached)
        return cached

    # the importer needs these extensions (same as NVIDIA's standalone example)
    enable_extension("omni.scene.optimizer.core")
    enable_extension("isaacsim.robot.schema")
    enable_extension("isaacsim.asset.importer.urdf")
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig

    import_config = URDFImporterConfig()
    import_config.urdf_path = urdf_path
    import_config.usd_path = output_dir                 # a directory; the importer picks the file name
    import_config.merge_fixed_joints = False            # keep tool0 as its own link
    import_config.fix_base = fixed_base
    import_config.collision_from_visuals = True
    import_config.collision_type = "Convex Decomposition" if convex_decomp else "Convex Hull"
    import_config.allow_self_collision = False
    import_config.joint_drive_type = "force"
    import_config.joint_target_type = "position"
    import_config.override_joint_stiffness = 1e6        # prepare_articulation applies the YAML gains afterwards
    import_config.override_joint_damping = 1e5
    import_config.run_asset_transformer = False
    import_config.run_multi_physics_conversion = False

    output = URDFImporter(import_config).import_urdf()
    if not output:
        raise RuntimeError(f"URDF import failed for {urdf_path}")
    print(f"imported {os.path.basename(urdf_path)} -> {output}")
    return output


# ---------------------------------------------------------------------------- physics setup
def prepare_articulation(stage, root_path, kp=1e6, kd=1e5, max_force=1e9):
    """Makes an imported robot controllable: one articulation root, and a position drive on every
    revolute/prismatic joint that lacks one. Safe to call on assets that already have these."""
    root = stage.GetPrimAtPath(root_path)
    if not root.IsValid():
        raise ValueError(f"robot root not found: {root_path}")

    has_root = any(prim.HasAPI(UsdPhysics.ArticulationRootAPI) for prim in Usd.PrimRange(root))
    if not has_root:
        UsdPhysics.ArticulationRootAPI.Apply(root)
        PhysxSchema.PhysxArticulationAPI.Apply(root)
        print(f"  added ArticulationRoot on {root_path}")

    drives_added = 0
    for prim in Usd.PrimRange(root):
        if prim.IsA(UsdPhysics.RevoluteJoint):
            drive_kind = "angular"
        elif prim.IsA(UsdPhysics.PrismaticJoint):
            drive_kind = "linear"
        else:
            continue
        if not prim.HasAPI(UsdPhysics.DriveAPI, drive_kind):
            drive = UsdPhysics.DriveAPI.Apply(prim, drive_kind)
            drive.CreateTypeAttr("force")
            drive.CreateStiffnessAttr(kp)
            drive.CreateDampingAttr(kd)
            drive.CreateMaxForceAttr(max_force)
            drive.CreateTargetPositionAttr(0.0)
            drives_added += 1
    if drives_added:
        print(f"  added {drives_added} position drives")


# ---------------------------------------------------------------------------- Lula robot description
def write_lula_description(spec, overwrite=False):
    """Writes <robot folder>/robot_description.yaml for Isaac's Lula IK from the URDF:
    the movable joints in chain order (cspace), the root link, and the home pose (default_q).
    Returns the path. Existing files are kept unless overwrite=True, so you can hand-edit them."""
    urdf_path = spec.kinematics_urdf or spec.usd
    if not urdf_path.endswith(".urdf"):
        raise ValueError("write_lula_description needs a URDF: set kinematics_urdf in the robot YAML")
    description_path = os.path.join(os.path.dirname(urdf_path), "robot_description.yaml")
    if os.path.exists(description_path) and not overwrite:
        return description_path

    robot = ElementTree.parse(urdf_path).getroot()
    joints = robot.findall("joint")
    child_links = {joint.find("child").get("link") for joint in joints}
    root_links = [link.get("name") for link in robot.findall("link") if link.get("name") not in child_links]
    if len(root_links) != 1:
        raise ValueError(f"URDF should have exactly one root link, found {root_links}")

    # walk the chain from the root so the cspace order matches the URDF joint order
    joint_by_parent = {}
    for joint in joints:
        joint_by_parent.setdefault(joint.find("parent").get("link"), []).append(joint)
    movable_joints = []
    frontier = [root_links[0]]
    while frontier:
        link = frontier.pop(0)
        for joint in joint_by_parent.get(link, []):
            if joint.get("type") in ("revolute", "continuous", "prismatic"):
                movable_joints.append(joint.get("name"))
            frontier.append(joint.find("child").get("link"))

    default_q = [float(v) for v in np.deg2rad(spec.home_deg)]
    if len(default_q) != len(movable_joints):
        raise ValueError(f"home_deg has {len(default_q)} values, URDF has {len(movable_joints)} movable joints")

    description = {
        "api_version": 1.0,
        "cspace": movable_joints,
        "root_link": root_links[0],
        "default_q": default_q,
        "acceleration_limits": [10.0] * len(movable_joints),    # [rad/s^2] used by RMPflow only
        "jerk_limits": [10000.0] * len(movable_joints),
        "cspace_to_urdf_rules": [],
        "composite_task_spaces": [],
    }
    with open(description_path, "w") as file:
        yaml.safe_dump(description, file, sort_keys=False)
    print(f"  wrote {description_path}")
    return description_path


# ---------------------------------------------------------------------------- the spec
class RobotSpec:
    def __init__(self, data):
        self.name = data["name"]
        self.usd = data["usd"]
        self.tool_link = data["tool_link"]
        self.root_prim = data.get("root_prim", "")
        self.home_deg = data["home_deg"]
        self.control = data.get("control", {})
        self.urdf_opts = data.get("urdf", {})
        self.kinematics_urdf = data.get("kinematics_urdf")       # URDF for the IK when usd is not one
        for key in ("kp", "kd"):                                 # YAML may parse 1.0e6 as a string
            if key in self.control:
                self.control[key] = float(self.control[key])

    @classmethod
    def load(cls, name):
        """Finds the robot folder under ROBOT_DIR by exact name or case-insensitive prefix
        ("KR210" matches "KR210_R3100_Ultra_CAD"), then the one YAML inside it."""
        if not os.path.isdir(ROBOT_DIR):
            raise KeyError(f"ROBOT_DIR does not exist: {ROBOT_DIR}")
        folders = [entry for entry in sorted(os.listdir(ROBOT_DIR)) if os.path.isdir(os.path.join(ROBOT_DIR, entry))]
        exact = [folder for folder in folders if folder == name]
        by_prefix = [folder for folder in folders if folder.lower().startswith(name.lower())]
        matches = exact or by_prefix
        if not matches:
            raise KeyError(f"no robot folder starting with '{name}' under {ROBOT_DIR} - available: {folders}")
        if len(matches) > 1:
            raise KeyError(f"'{name}' is ambiguous: {matches} - use a longer name")
        folder = os.path.join(ROBOT_DIR, matches[0])

        yaml_files = sorted(name for name in os.listdir(folder)
                            if name.endswith((".yaml", ".yml")) and name != "robot_description.yaml")
        if not yaml_files:
            raise KeyError(f"no robot .yaml in {folder}")
        if len(yaml_files) > 1:
            print(f"  note: several YAMLs in {folder}, using {yaml_files[0]}")
        yaml_path = os.path.join(folder, yaml_files[0])

        with open(yaml_path) as file:
            spec = cls(yaml.safe_load(file))
        spec.folder = folder
        if not spec.usd.startswith("/"):                         # relative = inside the robot folder
            spec.usd = os.path.join(folder, spec.usd)
        if spec.kinematics_urdf and not spec.kinematics_urdf.startswith("/"):
            spec.kinematics_urdf = os.path.join(folder, spec.kinematics_urdf)
        print(f"  robot '{spec.name}' from {yaml_path}")
        return spec

    def usd_path(self):
        """USD to put on the stage: Isaac library asset, local URDF (imported on demand), or local USD."""
        if self.usd.endswith(".urdf"):
            return urdf_to_usd(self.usd,
                               fixed_base=self.urdf_opts.get("fixed_base", True),
                               convex_decomp=self.urdf_opts.get("convex_decomp", False))
        if self.usd.startswith("/Isaac/"):
            assets_root = get_assets_root_path()
            if assets_root is None:
                raise RuntimeError("Isaac asset server not reachable - download the asset and use a local path")
            return assets_root + self.usd
        return self.usd

    @property
    def home(self):
        return np.deg2rad(self.home_deg)
