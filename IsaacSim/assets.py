"""USD/asset helpers: STL conversion, frames, references, bounding boxes, visibility, lighting.
Every function that touches the stage takes it as the first argument."""
import os
import asyncio
import numpy as np
import omni.kit.asset_converter
from pxr import UsdGeom, Usd, Gf, UsdLux
from isaacsim.core.utils.stage import add_reference_to_stage


def stl_to_usd(stl_path):
    """Converts STL -> USD next to the source file (once, or when the STL is newer). Returns the USD path."""
    usd_path = os.path.splitext(stl_path)[0] + ".usd"
    if not os.path.exists(stl_path):
        raise FileNotFoundError(f"File not found: {stl_path}")
    if not os.path.exists(usd_path) or os.path.getmtime(stl_path) > os.path.getmtime(usd_path):
        ctx = omni.kit.asset_converter.AssetConverterContext()
        ctx.use_meter_as_world_unit = True
        ctx.convert_stage_up_z = True
        ctx.ignore_materials = True
        ctx.merge_all_meshes = True

        async def _convert():
            task = omni.kit.asset_converter.get_instance().create_converter_task(stl_path, usd_path, None, ctx)
            return await task.wait_until_finished()
        ok = asyncio.get_event_loop().run_until_complete(_convert())
        print(f"converted {os.path.basename(stl_path)}: {ok}")
        if not ok:
            raise RuntimeError(f"conversion failed for {stl_path}")

        # make sure the file is Z-up in meters so no unitsResolve is added on reference
        s = Usd.Stage.Open(usd_path)
        up, mpu = UsdGeom.GetStageUpAxis(s), UsdGeom.GetStageMetersPerUnit(s)
        print(f"  written upAxis={up} metersPerUnit={mpu}")
        if up != UsdGeom.Tokens.z or mpu != 1.0:
            UsdGeom.SetStageUpAxis(s, UsdGeom.Tokens.z)
            UsdGeom.SetStageMetersPerUnit(s, 1.0)
            s.Save()
            print("  -> metadata fixed to Z-up, meters")
    else:
        print("using existing", usd_path)
    return usd_path


def make_frame(stage, path, translate=(0, 0, 0), rot_xyz_deg=(0, 0, 0), scale=1.0):
    """Empty Xform = coordinate frame. Pose is relative to the parent prim."""
    xform = UsdGeom.Xform.Define(stage, path)
    api = UsdGeom.XformCommonAPI(xform)
    api.SetTranslate(Gf.Vec3d(*translate))
    api.SetRotate(Gf.Vec3f(*rot_xyz_deg), UsdGeom.XformCommonAPI.RotationOrderXYZ)
    api.SetScale(Gf.Vec3f(scale, scale, scale))
    return xform


def place_usd(stage, usd_path, prim_path, translate=(0, 0, 0), rot_xyz_deg=(0, 0, 0),
              scale=1.0, instanceable=False):
    """Places one instance of a USD asset at prim_path with the given local pose."""
    prim = add_reference_to_stage(usd_path, prim_path)
    api = UsdGeom.XformCommonAPI(prim)
    api.SetTranslate(Gf.Vec3d(*translate))
    api.SetRotate(Gf.Vec3f(*rot_xyz_deg), UsdGeom.XformCommonAPI.RotationOrderXYZ)
    api.SetScale(Gf.Vec3f(scale, scale, scale))
    prim.SetInstanceable(instanceable)
    return prim


def bbox_of(stage, prim_path):
    """World-space (min, max) of a prim, or None if empty."""
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    r = cache.ComputeWorldBound(stage.GetPrimAtPath(prim_path)).ComputeAlignedRange()
    if r.IsEmpty():
        return None
    return np.array(r.GetMin()), np.array(r.GetMax())


def print_bbox(stage, prim_path):
    bb = bbox_of(stage, prim_path)
    if bb is None:
        print(f"{prim_path}: EMPTY - no geometry loaded")
    else:
        mn, mx = bb
        print(f"{prim_path}: min {np.round(mn, 3)} max {np.round(mx, 3)} size {np.round(mx - mn, 3)} m")


def make_double_sided(stage, prim_path):
    """RTX sensors only hit front faces; STL normals are not always consistent."""
    for p in Usd.PrimRange(stage.GetPrimAtPath(prim_path)):
        if p.IsA(UsdGeom.Mesh):
            UsdGeom.Mesh(p).GetDoubleSidedAttr().Set(True)


def hide_prim(stage, prim_path):
    """Hides a prim (and its children) from viewport AND sensors - visibility is shared."""
    prim = stage.GetPrimAtPath(prim_path)
    if not prim.IsValid():
        print("!! hide_prim: no prim at", prim_path)
        return
    UsdGeom.Imageable(prim).MakeInvisible()


def make_tube(stage, path, r_outer, r_inner, height, segments=128):
    """Hollow tube mesh (open ends), axis along Z, centered at the prim origin."""
    n = segments
    ang = np.linspace(0, 2 * np.pi, n, endpoint=False)
    z0, z1 = -height / 2, height / 2
    pts = []
    for r in (r_outer, r_inner):
        for z in (z0, z1):
            pts += [(r * np.cos(a), r * np.sin(a), z) for a in ang]

    def v(k, i):  # ring k (0=outer bottom, 1=outer top, 2=inner bottom, 3=inner top)
        return k * n + (i % n)

    faces, counts = [], []
    for i in range(n):
        faces += [v(0, i), v(0, i + 1), v(1, i + 1), v(1, i)]       # outer wall
        faces += [v(2, i + 1), v(2, i), v(3, i), v(3, i + 1)]       # inner wall
        faces += [v(1, i), v(1, i + 1), v(3, i + 1), v(3, i)]       # top rim
        faces += [v(0, i + 1), v(0, i), v(2, i), v(2, i + 1)]       # bottom rim
        counts += [4, 4, 4, 4]
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([Gf.Vec3f(*p) for p in pts])
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(faces)
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDoubleSidedAttr(True)
    return mesh


def add_default_lighting(stage):
    """Dome light (ambient sky) + distant light (sun). Sensors are unaffected; this is for the viewport."""
    dome = UsdLux.DomeLight.Define(stage, "/World/Lights/Dome")
    dome.CreateIntensityAttr(1000.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/Lights/Sun")
    sun.CreateIntensityAttr(3000.0)
    sun.CreateAngleAttr(0.53)
    UsdGeom.XformCommonAPI(sun).SetRotate(Gf.Vec3f(-45, 30, 0))
    UsdGeom.XformCommonAPI(sun).SetTranslate(Gf.Vec3d(0, 0, 15))     # gizmo only; direction is what matters
    UsdGeom.XformCommonAPI(dome).SetTranslate(Gf.Vec3d(0, 0, 15))
    gp_light = stage.GetPrimAtPath("/World/defaultGroundPlane/SphereLight")
    if gp_light.IsValid():
        UsdGeom.Imageable(gp_light).MakeInvisible()

def make_camera_body(stage, path, size=(0.04, 0.06, 0.03), lens_r=0.01, lens_len=0.015,
                     color=(0.15, 0.15, 0.15)):
    """A small box with a cylinder 'lens' on its +x face. Camera looks along +x, so place the
    camera prim at x = size[0]/2 + lens_len so the body is not in the image."""
    body = UsdGeom.Xform.Define(stage, path)
    box = UsdGeom.Cube.Define(stage, path + "/box")
    box.GetSizeAttr().Set(1.0)
    UsdGeom.XformCommonAPI(box).SetScale(Gf.Vec3f(*size))
    box.GetDisplayColorAttr().Set([Gf.Vec3f(*color)])
    lens = UsdGeom.Cylinder.Define(stage, path + "/lens")
    lens.GetAxisAttr().Set("X")
    lens.GetRadiusAttr().Set(lens_r)
    lens.GetHeightAttr().Set(lens_len)
    UsdGeom.XformCommonAPI(lens).SetTranslate(Gf.Vec3d(size[0] / 2 + lens_len / 2, 0, 0))
    lens.GetDisplayColorAttr().Set([Gf.Vec3f(0.05, 0.05, 0.05)])
    return body.GetPrim()
