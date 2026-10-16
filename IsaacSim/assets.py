"""USD helpers: STL conversion, coordinate frames, model references, bounding boxes, visibility,
collision, simple generated meshes and lighting.

Every function takes the stage as its first argument and returns the prim (or path) it made,
so scene.py reads as a list of "make this, place it there".
Nothing in here touches physics state - these functions only build the USD scene description,
and must therefore be called before world.reset()."""
import os
import asyncio
import numpy as np
import omni.kit.asset_converter
from pxr import UsdGeom, Usd, Gf, UsdLux, UsdPhysics
from isaacsim.core.utils.stage import add_reference_to_stage


# ---------------------------------------------------------------------------- model files
def stl_to_usd(stl_path):
    """Converts an STL to a USD file next to it (meters, Z up, one merged mesh).

    The conversion runs only when the USD is missing or the STL is newer, so repeated runs are fast.
    Returns the path of the USD file."""
    usd_path = os.path.splitext(stl_path)[0] + ".usd"
    if not os.path.exists(stl_path):
        raise FileNotFoundError(f"File not found: {stl_path}")

    usd_is_current = os.path.exists(usd_path) and os.path.getmtime(usd_path) >= os.path.getmtime(stl_path)
    if usd_is_current:
        print("using existing", usd_path)
        return usd_path

    converter_settings = omni.kit.asset_converter.AssetConverterContext()
    converter_settings.use_meter_as_world_unit = True
    converter_settings.convert_stage_up_z = True
    converter_settings.ignore_materials = True
    converter_settings.merge_all_meshes = True

    async def run_conversion():
        task = omni.kit.asset_converter.get_instance().create_converter_task(stl_path,
                                                                             usd_path,
                                                                             None,
                                                                             converter_settings)
        return await task.wait_until_finished()

    success = asyncio.get_event_loop().run_until_complete(run_conversion())
    print(f"converted {os.path.basename(stl_path)}: {success}")
    if not success:
        raise RuntimeError(f"conversion failed for {stl_path}")

    # The file must say "Z up, meters" itself, otherwise USD inserts a correction transform
    # (unitsResolve) every time the file is referenced, which shows up as a surprise rotation.
    converted_stage = Usd.Stage.Open(usd_path)
    up_axis = UsdGeom.GetStageUpAxis(converted_stage)
    meters_per_unit = UsdGeom.GetStageMetersPerUnit(converted_stage)
    print(f"  written upAxis={up_axis} metersPerUnit={meters_per_unit}")
    if up_axis != UsdGeom.Tokens.z or meters_per_unit != 1.0:
        UsdGeom.SetStageUpAxis(converted_stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(converted_stage, 1.0)
        converted_stage.Save()
        print("  -> metadata fixed to Z-up, meters")
    return usd_path


# ---------------------------------------------------------------------------- frames and placement
def make_frame(stage, path, translate=(0, 0, 0), rot_xyz_deg=(0, 0, 0), scale=1.0):
    """An empty Xform = a coordinate frame. Children inherit its pose.
    The pose is relative to the parent prim."""
    frame = UsdGeom.Xform.Define(stage, path)
    pose = UsdGeom.XformCommonAPI(frame)
    pose.SetTranslate(Gf.Vec3d(*translate))
    pose.SetRotate(Gf.Vec3f(*rot_xyz_deg),
                   UsdGeom.XformCommonAPI.RotationOrderXYZ)
    pose.SetScale(Gf.Vec3f(scale, scale, scale))
    return frame


def place_usd(stage, usd_path, prim_path, translate=(0, 0, 0), rot_xyz_deg=(0, 0, 0), scale=1.0):
    """Places one copy of a USD model at prim_path (a reference: the file is not copied into the stage).
    The same file can be placed many times.

    Prefer to leave the pose at its defaults and put the real pose on a parent frame (make_frame):
    a referenced prim carries the file's own transform stack, and XformCommonAPI refuses to change
    it when that stack is not in its standard form. The warning below tells you when that happened."""
    prim = add_reference_to_stage(usd_path, prim_path)
    pose = UsdGeom.XformCommonAPI(prim)
    pose_was_set = pose.SetTranslate(Gf.Vec3d(*translate))
    pose_was_set &= pose.SetRotate(Gf.Vec3f(*rot_xyz_deg),
                                   UsdGeom.XformCommonAPI.RotationOrderXYZ)
    pose_was_set &= pose.SetScale(Gf.Vec3f(scale, scale, scale))
    if not pose_was_set:
        print(f"!! place_usd: could not set the pose on {prim_path} - put the pose on a parent frame instead")
    return prim


# ---------------------------------------------------------------------------- inspection
def bbox_of(stage, prim_path):
    """World-space (min corner, max corner) of everything under prim_path, or None if it has no geometry."""
    bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    bounds = bbox_cache.ComputeWorldBound(stage.GetPrimAtPath(prim_path)).ComputeAlignedRange()
    if bounds.IsEmpty():
        return None
    return np.array(bounds.GetMin()), np.array(bounds.GetMax())


def print_bbox(stage, prim_path):
    """Prints the bounding box - the quickest way to check units and placement of a loaded model."""
    bounds = bbox_of(stage, prim_path)
    if bounds is None:
        print(f"{prim_path}: EMPTY - no geometry loaded")
        return
    min_corner, max_corner = bounds
    print(f"{prim_path}: min {np.round(min_corner, 3)} max {np.round(max_corner, 3)} "
          f"size {np.round(max_corner - min_corner, 3)} m")


# ---------------------------------------------------------------------------- mesh properties
def make_double_sided(stage, prim_path):
    """Makes every mesh under prim_path visible from both sides.
    RTX sensors only hit front faces, and STL files do not always have consistent normals."""
    for prim in Usd.PrimRange(stage.GetPrimAtPath(prim_path)):
        if prim.IsA(UsdGeom.Mesh):
            UsdGeom.Mesh(prim).GetDoubleSidedAttr().Set(True)


def set_color(stage, prim_path, rgb):
    """Sets the display color of every mesh under prim_path. rgb in 0..1, e.g. (0.3, 0.3, 0.3) = dark grey."""
    for prim in Usd.PrimRange(stage.GetPrimAtPath(prim_path)):
        if prim.IsA(UsdGeom.Mesh):
            UsdGeom.Mesh(prim).GetDisplayColorAttr().Set([Gf.Vec3f(*rgb)])


def make_dynamic(stage, prim_path, mass):
    """Turns a prim into a dynamic rigid body: it has mass, gravity acts on it, and it can be
    pushed, lifted and dropped. Collision must already be enabled on its meshes (add_collision)."""
    prim = stage.GetPrimAtPath(prim_path)
    UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(float(mass))


def hide_prim(stage, prim_path):
    """Hides a prim and its children. Visibility is shared by the viewport AND the sensors."""
    prim = stage.GetPrimAtPath(prim_path)
    if not prim.IsValid():
        print("!! hide_prim: no prim at", prim_path)
        return
    UsdGeom.Imageable(prim).MakeInvisible()


def add_collision(stage, prim_path, approximation="none", kinematic=False):
    """Enables collision on every mesh under prim_path.

    approximation   the shape PhysX uses instead of the exact mesh:
        "none"                  exact triangle mesh; only allowed on static or kinematic objects
        "convexHull"            one convex shell (hollows are filled in); fast
        "convexDecomposition"   many convex pieces; keeps hollows and gaps, slower to build
        "boundingCube"          a box around the whole thing
    kinematic       True for objects we move ourselves every frame (the riser): PhysX then treats
                    them as moving walls that push other bodies but are never pushed back."""
    root = stage.GetPrimAtPath(prim_path)
    if not root.IsValid():
        raise ValueError(f"add_collision: no prim at {prim_path}")

    if kinematic:
        rigid_body = UsdPhysics.RigidBodyAPI.Apply(root)
        rigid_body.CreateKinematicEnabledAttr(True)

    mesh_count = 0
    for prim in Usd.PrimRange(root):
        if not prim.IsA(UsdGeom.Mesh):
            continue
        UsdPhysics.CollisionAPI.Apply(prim)
        mesh_collision = UsdPhysics.MeshCollisionAPI.Apply(prim)
        mesh_collision.CreateApproximationAttr(approximation)
        mesh_count += 1

    kinematic_text = ", kinematic" if kinematic else ""
    print(f"  collision on {mesh_count} meshes under {prim_path} ({approximation}{kinematic_text})")


# ---------------------------------------------------------------------------- generated meshes
def make_tube(stage, path, r_outer, r_inner, height, segments=128):
    """A hollow tube (open ends), axis along Z, centered on the prim origin.
    Used as the thin 'scan band' the lidar sees when the real riser is hidden."""
    angles = np.linspace(0, 2 * np.pi, segments, endpoint=False)
    z_bottom, z_top = -height / 2, height / 2

    # four rings of points: outer bottom, outer top, inner bottom, inner top
    points = []
    for radius in (r_outer, r_inner):
        for z in (z_bottom, z_top):
            points += [(radius * np.cos(angle), radius * np.sin(angle), z) for angle in angles]

    def vertex(ring, index):
        return ring * segments + (index % segments)

    face_indices, face_counts = [], []
    for i in range(segments):
        face_indices += [vertex(0, i), vertex(0, i + 1), vertex(1, i + 1), vertex(1, i)]       # outer wall
        face_indices += [vertex(2, i + 1), vertex(2, i), vertex(3, i), vertex(3, i + 1)]       # inner wall
        face_indices += [vertex(1, i), vertex(1, i + 1), vertex(3, i + 1), vertex(3, i)]       # top rim
        face_indices += [vertex(0, i + 1), vertex(0, i), vertex(2, i), vertex(2, i + 1)]       # bottom rim
        face_counts += [4, 4, 4, 4]

    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([Gf.Vec3f(*point) for point in points])
    mesh.CreateFaceVertexCountsAttr(face_counts)
    mesh.CreateFaceVertexIndicesAttr(face_indices)
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDoubleSidedAttr(True)
    return mesh


def make_camera_body(stage, path, size=(0.04, 0.06, 0.03), lens_radius=0.01, lens_length=0.015,
                     color=(0.15, 0.15, 0.15)):
    """A small box with a cylinder 'lens' on its +x face, so the camera is visible on the arm.
    The camera prim should sit just outside the lens (x = size[0]/2 + lens_length) so the housing
    is not in the image."""
    body = UsdGeom.Xform.Define(stage, path)

    box = UsdGeom.Cube.Define(stage, path + "/box")
    box.GetSizeAttr().Set(1.0)
    UsdGeom.XformCommonAPI(box).SetScale(Gf.Vec3f(*size))
    box.GetDisplayColorAttr().Set([Gf.Vec3f(*color)])

    lens = UsdGeom.Cylinder.Define(stage, path + "/lens")
    lens.GetAxisAttr().Set("X")
    lens.GetRadiusAttr().Set(lens_radius)
    lens.GetHeightAttr().Set(lens_length)
    UsdGeom.XformCommonAPI(lens).SetTranslate(Gf.Vec3d(size[0] / 2 + lens_length / 2, 0, 0))
    lens.GetDisplayColorAttr().Set([Gf.Vec3f(0.05, 0.05, 0.05)])

    return body.GetPrim()


# ---------------------------------------------------------------------------- lighting
def add_default_lighting(stage):
    """A dome light (sky) and a distant light (sun). Only affects the viewport, not the sensors."""
    dome = UsdLux.DomeLight.Define(stage, "/World/Lights/Dome")
    dome.CreateIntensityAttr(1000.0)
    UsdGeom.XformCommonAPI(dome).SetTranslate(Gf.Vec3d(0, 0, 15))

    sun = UsdLux.DistantLight.Define(stage, "/World/Lights/Sun")
    sun.CreateIntensityAttr(3000.0)
    sun.CreateAngleAttr(0.53)
    UsdGeom.XformCommonAPI(sun).SetRotate(Gf.Vec3f(-45, 30, 0))
    UsdGeom.XformCommonAPI(sun).SetTranslate(Gf.Vec3d(0, 0, 15))       # only moves the gizmo; direction is what matters

    # the default ground plane brings its own point light; it looks odd next to the sun
    ground_plane_light = stage.GetPrimAtPath("/World/defaultGroundPlane/SphereLight")
    if ground_plane_light.IsValid():
        UsdGeom.Imageable(ground_plane_light).MakeInvisible()