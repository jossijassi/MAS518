"""Two flexible cables, simulated as chains of rigid capsule segments.

    cables = add_cables(stage)          # in scene.build(), before world.reset()
    cables[0].end_path                  # last segment = the free end the arm will grip later
    cables[0].segment_paths             # all segments, top first

How a cable is built (one PhysX articulation per cable):

    anchor ==fixed== seg_0 --joint_1-- seg_1 --joint_2-- ... --joint_N-1-- seg_N-1 (free end)

    segment   capsule rigid body, CABLE_DIAMETER thick, CABLE_SEGMENT_LENGTH long, mass from
              CABLE_MASS_PER_METER, analytic capsule collision
    joint     spherical (D6 with the translations locked) between neighbouring segment ends:
                bending (rotY, rotZ)  spring = EI / segment length, limited by the minimum bend radius
                twist   (rotX)        spring = GJ / segment length
              the springs pull every joint back to straight, so the cable behaves like a stiff
              hose instead of a loose chain; the dampers stop it from ringing
    anchor    fixed joint from the world to the first segment (CABLE_FIXED_TOP), e.g. where the
              cables come off a reel or a hang-off; False = the cable is completely free

The two cables are CABLE_SPACING apart (center to center), side by side along CABLE_SPACING_AXIS,
and are laid out straight from their anchor along CABLE_DIRECTION. Gravity takes over when the
simulation starts. The initial straight layout must not go through the deck or anything else."""
import math
from types import SimpleNamespace
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade, PhysxSchema

import sim_config as config


CABLES_ROOT = "/World/Cables"


# ---------------------------------------------------------------------------- helpers
def quaternion_x_to(direction):
    """Rotation (Gf.Quatf) that turns the +x axis onto `direction` (the capsule axis is x)."""
    rotation = Gf.Rotation(Gf.Vec3d(1.0, 0.0, 0.0), Gf.Vec3d(*[float(v) for v in direction]))
    quaternion = rotation.GetQuat()
    return Gf.Quatf(float(quaternion.GetReal()), Gf.Vec3f(*[float(v) for v in quaternion.GetImaginary()]))


def bind_color(stage, prim_path, rgb):
    """Bound UsdPreviewSurface material, so the color wins over anything the children carry."""
    material_path = f"{prim_path}/Looks/CableMaterial"
    material = UsdShade.Material.Define(stage, material_path)
    shader = UsdShade.Shader.Define(stage, f"{material_path}/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.6)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(prim_path)).Bind(
        material, bindingStrength=UsdShade.Tokens.strongerThanDescendants)


def add_rotation_drive(joint_prim, axis, stiffness_per_radian, damping_per_radian):
    """Spring + damper toward 0 deg on one rotation axis of a joint. USD angular drives are
    specified per degree, so the per-radian values are converted here."""
    drive = UsdPhysics.DriveAPI.Apply(joint_prim, axis)
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(stiffness_per_radian * math.pi / 180.0)
    drive.CreateDampingAttr(damping_per_radian * math.pi / 180.0)
    drive.CreateTargetPositionAttr(0.0)
    drive.CreateMaxForceAttr(1.0e9)


def lock_axis(joint_prim, axis):
    """A D6 axis whose lower limit is above its upper limit is locked."""
    limit = UsdPhysics.LimitAPI.Apply(joint_prim, axis)
    limit.CreateLowAttr(1.0)
    limit.CreateHighAttr(-1.0)


def limit_axis(joint_prim, axis, max_angle_deg):
    limit = UsdPhysics.LimitAPI.Apply(joint_prim, axis)
    limit.CreateLowAttr(-max_angle_deg)
    limit.CreateHighAttr(max_angle_deg)


# ---------------------------------------------------------------------------- one cable
def build_cable(stage, cable_path, anchor_position, direction, color):
    """Builds one cable from `anchor_position` along `direction` (unit vector). Returns its paths."""
    radius = config.CABLE_DIAMETER / 2.0
    segment_length = config.CABLE_SEGMENT_LENGTH
    segment_count = max(2, int(round(config.CABLE_LENGTH / segment_length)))
    segment_mass = config.CABLE_MASS_PER_METER * segment_length
    orientation = quaternion_x_to(direction)

    # joint springs from the cable's bending (EI) and torsional (GJ) stiffness
    bending_stiffness = config.CABLE_BENDING_STIFFNESS / segment_length       # [N m / rad]
    torsion_stiffness = config.CABLE_TORSION_STIFFNESS / segment_length       # [N m / rad]
    max_bend_per_joint_deg = math.degrees(segment_length / config.CABLE_MIN_BEND_RADIUS)

    # the cable root carries the articulation: one solver island per cable
    root_prim = UsdGeom.Xform.Define(stage, cable_path).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(root_prim)
    articulation = PhysxSchema.PhysxArticulationAPI.Apply(root_prim)
    articulation.CreateSolverPositionIterationCountAttr(config.CABLE_SOLVER_ITERATIONS)
    articulation.CreateSolverVelocityIterationCountAttr(4)
    articulation.CreateEnabledSelfCollisionsAttr(False)    # neighbouring capsules overlap at the ends

    # segments: capsules along +x in their own frame, rotated onto the cable direction
    segment_paths = []
    for index in range(segment_count):
        center = np.asarray(anchor_position) + direction * (index + 0.5) * segment_length
        segment_path = f"{cable_path}/seg_{index:03d}"
        capsule = UsdGeom.Capsule.Define(stage, segment_path)
        capsule.CreateAxisAttr("X")
        capsule.CreateRadiusAttr(radius)
        capsule.CreateHeightAttr(max(segment_length - 2.0 * radius, 0.001))   # height excludes the caps
        capsule.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in center]))
        capsule.AddOrientOp().Set(orientation)

        segment_prim = capsule.GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(segment_prim)
        UsdPhysics.CollisionAPI.Apply(segment_prim)
        UsdPhysics.MassAPI.Apply(segment_prim).CreateMassAttr(segment_mass)
        segment_paths.append(segment_path)

    # joints between neighbouring segments: end of the previous one to the start of the next one
    for index in range(1, segment_count):
        joint = UsdPhysics.Joint.Define(stage, f"{cable_path}/joint_{index:03d}")
        joint.CreateBody0Rel().SetTargets([Sdf.Path(segment_paths[index - 1])])
        joint.CreateBody1Rel().SetTargets([Sdf.Path(segment_paths[index])])
        joint.CreateLocalPos0Attr(Gf.Vec3f(segment_length / 2.0, 0.0, 0.0))
        joint.CreateLocalPos1Attr(Gf.Vec3f(-segment_length / 2.0, 0.0, 0.0))
        joint.CreateLocalRot0Attr(Gf.Quatf(1.0))
        joint.CreateLocalRot1Attr(Gf.Quatf(1.0))

        joint_prim = joint.GetPrim()
        for axis in ("transX", "transY", "transZ"):
            lock_axis(joint_prim, axis)
        for axis in ("rotY", "rotZ"):                    # bending
            limit_axis(joint_prim, axis, max_bend_per_joint_deg)
            add_rotation_drive(joint_prim, axis, bending_stiffness, config.CABLE_BENDING_DAMPING)
        add_rotation_drive(joint_prim, "rotX", torsion_stiffness, config.CABLE_BENDING_DAMPING)   # twist

    # anchor: the first segment's start is fixed in the world
    if config.CABLE_FIXED_TOP:
        anchor = UsdPhysics.FixedJoint.Define(stage, f"{cable_path}/anchor")
        anchor.CreateBody1Rel().SetTargets([Sdf.Path(segment_paths[0])])     # body0 empty = the world
        anchor.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in anchor_position]))
        anchor.CreateLocalRot0Attr(orientation)
        anchor.CreateLocalPos1Attr(Gf.Vec3f(-segment_length / 2.0, 0.0, 0.0))
        anchor.CreateLocalRot1Attr(Gf.Quatf(1.0))

    bind_color(stage, cable_path, color)
    return SimpleNamespace(root_path=cable_path,
                           segment_paths=segment_paths,
                           top_path=segment_paths[0],
                           end_path=segment_paths[-1],
                           segment_length=segment_length)


# ---------------------------------------------------------------------------- both cables
def add_cables(stage):
    """The two cables, side by side CABLE_SPACING apart (center to center). Returns a list of the
    cable namespaces (root_path, segment_paths, top_path, end_path, segment_length)."""
    UsdGeom.Xform.Define(stage, CABLES_ROOT)
    direction = np.asarray(config.CABLE_DIRECTION, dtype=float)
    direction /= np.linalg.norm(direction)
    spacing_axis = np.asarray(config.CABLE_SPACING_AXIS, dtype=float)
    spacing_axis -= direction * np.dot(spacing_axis, direction)      # keep it perpendicular to the cables
    spacing_axis /= np.linalg.norm(spacing_axis)

    cables = []
    for index, side in enumerate((-0.5, 0.5)):
        anchor_position = np.asarray(config.CABLE_ANCHOR_POS, dtype=float) + spacing_axis * side * config.CABLE_SPACING
        cable = build_cable(stage, f"{CABLES_ROOT}/cable_{index}", anchor_position, direction,
                            config.CABLE_COLORS[index])
        cables.append(cable)
        print(f"  cable {index}: {len(cable.segment_paths)} segments of {cable.segment_length * 1000:.0f} mm, "
              f"anchor {np.round(anchor_position, 4).tolist()}, free end {cable.end_path}")
    return cables
