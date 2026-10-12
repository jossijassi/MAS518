"""Robot registry: one YAML per arm in robots/, plus URDF->USD import for arms exported from Onshape.
Everything that differs between robots lives in the YAML; the simulation code never sees the robot name."""
import os
import numpy as np
import yaml
import omni.kit.commands
from isaacsim.storage.native import get_assets_root_path
from isaacsim.core.utils.extensions import enable_extension
from pxr import Usd, UsdPhysics, PhysxSchema


ROBOT_DIR = "/home/pc/MAS518/CAD/RobotArms"

def urdf_to_usd(urdf_path, fixed_base=True, convex_decomp=False):
    """Imports a URDF with the Isaac Sim 6 URDF importer into <urdf folder>/usd/ (once, or when the
    URDF is newer). Returns the path of the generated main USD file."""
    urdf_path = os.path.abspath(urdf_path)
    out_dir = os.path.join(os.path.dirname(urdf_path), "usd")

    def newest_usd():
        if not os.path.isdir(out_dir):
            return None
        files = [os.path.join(d, f) for d, _, fs in os.walk(out_dir)
                 for f in fs if f.endswith((".usd", ".usda", ".usdc"))]
        files = [f for f in files if os.path.getmtime(f) > os.path.getmtime(urdf_path)]
        return max(files, key=os.path.getmtime) if files else None

    cached = newest_usd()
    if cached:
        print("using existing", cached)
        return cached

    # the importer needs these two extensions (same as NVIDIA's standalone example)
    enable_extension("omni.scene.optimizer.core")
    enable_extension("isaacsim.robot.schema")
    enable_extension("isaacsim.asset.importer.urdf")
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig

    cfg = URDFImporterConfig()
    cfg.urdf_path = urdf_path
    cfg.usd_path = out_dir                        # directory, the importer picks the file name
    cfg.merge_fixed_joints = True
    cfg.fix_base = fixed_base
    cfg.collision_from_visuals = True             # Onshape exports usually have no <collision>
    cfg.collision_type = "Convex Decomposition" if convex_decomp else "Convex Hull"
    cfg.allow_self_collision = False
    cfg.joint_drive_type = "force"
    cfg.joint_target_type = "position"
    cfg.override_joint_stiffness = 1e6            # prepare_articulation overrides with the YAML gains anyway
    cfg.override_joint_damping = 1e5
    cfg.run_asset_transformer = False
    cfg.run_multi_physics_conversion = False

    out = URDFImporter(cfg).import_urdf()
    if not out:
        raise RuntimeError(f"URDF import failed for {urdf_path}")
    print(f"imported {os.path.basename(urdf_path)} -> {out}")
    return out

def prepare_articulation(stage, root_path, kp=1e6, kd=1e5, max_force=1e5):
    """Makes an imported assembly controllable: one articulation root, and a position drive on every
    revolute/prismatic joint that lacks one. Safe to call on assets that already have these."""
    root = stage.GetPrimAtPath(root_path)
    if not root.IsValid():
        raise ValueError(f"robot root not found: {root_path}")

    # articulation root: exactly one, on the robot root
    has_root = any(p.HasAPI(UsdPhysics.ArticulationRootAPI) for p in Usd.PrimRange(root))
    if not has_root:
        UsdPhysics.ArticulationRootAPI.Apply(root)
        PhysxSchema.PhysxArticulationAPI.Apply(root)
        print(f"  added ArticulationRoot on {root_path}")

    # position drives on joints that have none
    n = 0
    for p in Usd.PrimRange(root):
        if p.IsA(UsdPhysics.RevoluteJoint):
            kind = "angular"
        elif p.IsA(UsdPhysics.PrismaticJoint):
            kind = "linear"
        else:
            continue
        if not p.HasAPI(UsdPhysics.DriveAPI, kind):
            d = UsdPhysics.DriveAPI.Apply(p, kind)
            d.CreateTypeAttr("force")
            d.CreateStiffnessAttr(kp)
            d.CreateDampingAttr(kd)
            d.CreateMaxForceAttr(max_force)
            d.CreateTargetPositionAttr(0.0)
            n += 1
    if n:
        print(f"  added {n} position drives")

def set_joint_velocity_limits(stage, root_path, dof_names, qd_max_deg):
    from pxr import PhysxSchema
    for name, v in zip(dof_names, qd_max_deg):
        for p in Usd.PrimRange(stage.GetPrimAtPath(root_path)):
            if p.GetName() == name and p.IsA(UsdPhysics.Joint):
                PhysxSchema.PhysxJointAPI.Apply(p).CreateMaxJointVelocityAttr(float(v))

class RobotSpec:
    def __init__(self, d):
        self.name      = d["name"]
        self.usd       = d["usd"]
        self.tool_link = d["tool_link"]
        self.root_prim = d.get("root_prim", "")
        self.home_deg  = d["home_deg"]
        self.control   = d.get("control", {})
        self.task      = d.get("task", {})
        self.urdf_opts = d.get("urdf", {})
        self.control = d.get("control", {})
        for k in ("kp", "kd"):
            if k in self.control:
                self.control[k] = float(self.control[k])

    @classmethod
    def load(cls, name):
        """Finds the robot folder under ROBOT_DIR by exact name or case-insensitive prefix
        ("KR210" matches "KR210 L150 v3"), then the YAML inside it. Relative 'usd' paths
        in the YAML resolve from that folder."""
        if not os.path.isdir(ROBOT_DIR):
            raise KeyError(f"ROBOT_DIR does not exist: {ROBOT_DIR}")
        dirs = [d for d in sorted(os.listdir(ROBOT_DIR)) if os.path.isdir(os.path.join(ROBOT_DIR, d))]
        exact = [d for d in dirs if d == name]
        prefix = [d for d in dirs if d.lower().startswith(name.lower())]
        matches = exact or prefix
        if not matches:
            raise KeyError(f"no robot folder starting with '{name}' under {ROBOT_DIR} - available: {dirs}")
        if len(matches) > 1:
            raise KeyError(f"'{name}' is ambiguous: {matches} - use a longer name")
        folder = os.path.join(ROBOT_DIR, matches[0])

        yamls = sorted(f for f in os.listdir(folder) if f.endswith((".yaml", ".yml")))
        if not yamls:
            raise KeyError(f"no .yaml in {folder}")
        if len(yamls) > 1:
            print(f"  note: several YAMLs in {folder}, using {yamls[0]}")
        path = os.path.join(folder, yamls[0])

        with open(path) as f:
            spec = cls(yaml.safe_load(f))
        spec.folder = folder
        if not spec.usd.startswith("/"):                      # neither absolute nor /Isaac/...
            spec.usd = os.path.join(folder, spec.usd)
        print(f"  robot '{spec.name}' from {path}")
        return spec

    def usd_path(self):
        """Resolves the 'usd' field: Isaac library asset, local URDF (imported on demand), or local USD."""
        if self.usd.endswith(".urdf"):
            return urdf_to_usd(self.usd,
                               fixed_base=self.urdf_opts.get("fixed_base", True),
                               convex_decomp=self.urdf_opts.get("convex_decomp", False))
        if self.usd.startswith("/Isaac/"):
            root = get_assets_root_path()
            if root is None:
                raise RuntimeError("Isaac asset server not reachable - download the asset and use a local path")
            return root + self.usd
        return self.usd

    @property
    def home(self):
        return np.deg2rad(self.home_deg)

    