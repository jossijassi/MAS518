"""Camera mounted on the tool link, with a small box + lens model so you can see it on the arm.
CAM_OFFSET / CAM_ROT in sim_config place the housing in the tool frame; the camera sits at the lens
and looks along the housing's +x axis. read() returns the latest RGB image (HxWx3 uint8).
axis_in_tool() gives the viewing direction in the tool frame so the arm can aim the camera."""
import numpy as np
from pxr import Usd, UsdGeom, Gf
from isaacsim.sensors.camera import Camera
from isaacsim.core.utils.rotations import euler_angles_to_quat

import sim_config as C
import assets as A

BODY_SIZE = (0.04, 0.06, 0.03)   # [m] camera housing x, y, z
LENS_LEN  = 0.015                # [m]


class ToolCamera:
    def __init__(self, ctx):
        self.stage, self.tool_path = ctx.stage, ctx.tool_path

        # housing: a child of the tool link, so it follows the arm
        body_path = ctx.tool_path + "/CameraBody"
        body = A.make_camera_body(ctx.stage, body_path, size=BODY_SIZE, lens_len=LENS_LEN)
        xf = UsdGeom.XformCommonAPI(body)
        xf.SetTranslate(Gf.Vec3d(*C.CAM_OFFSET))
        xf.SetRotate(Gf.Vec3f(*C.CAM_ROT))

        # sensor: a child of the housing, just outside the lens, looking along the housing's +x
        self.path = body_path + "/Camera"
        self.cam = Camera(prim_path=self.path,
                          translation=np.array([BODY_SIZE[0] / 2 + LENS_LEN + 0.002, 0.0, 0.0]),
                          orientation=euler_angles_to_quat(np.zeros(3)),
                          frequency=C.CAM_HZ,
                          resolution=C.CAM_RES)
        self.win = None
        print(f"  tool camera at {self.path}")

    def axis_in_tool(self):
        """Camera viewing direction as a unit vector in the tool link frame.
        USD cameras look along their local -z."""
        t = Usd.TimeCode.Default()
        m_cam = UsdGeom.Xformable(self.stage.GetPrimAtPath(self.path)).ComputeLocalToWorldTransform(t)
        m_tool = UsdGeom.Xformable(self.stage.GetPrimAtPath(self.tool_path)).ComputeLocalToWorldTransform(t)
        fwd = (m_cam * m_tool.GetInverse()).TransformDir(Gf.Vec3d(0, 0, -1))
        v = np.array(fwd, dtype=float)
        return v / np.linalg.norm(v)

    def initialize(self):
        """Call after world.reset()."""
        self.cam.initialize()
        ap = self.cam.get_horizontal_aperture()                 # [mm]
        self.cam.set_focal_length(ap / (2.0 * np.tan(np.radians(C.CAM_HFOV_DEG) / 2.0)))
        if C.CAM_WINDOW:
            from omni.kit.viewport.utility import create_viewport_window
            self.win = create_viewport_window("ToolCam", width=C.CAM_RES[0] // 2, height=C.CAM_RES[1] // 2)
            self.win.viewport_api.set_active_camera(self.path)

    def read(self):
        """Latest RGB image or None if no frame yet."""
        rgba = self.cam.get_rgba()
        return None if rgba is None or rgba.size == 0 else rgba[..., :3]
