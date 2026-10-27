"""Cameras in the scene: one mounted on the arm's tool link, one fixed on the rig.

MountedCamera is generic: a camera housing (STL) placed on any prim, with the sensor at the lens.
    camera.read()                       latest RGB image (HxWx3 uint8) or None
    camera.axis_in_parent()             viewing direction in the parent prim's frame
    camera.up_in_parent()               top-of-image direction in the parent prim's frame
For the tool camera these two define the arm's "tool axis" and "tool up"."""
import numpy as np
from pxr import Usd, UsdGeom, Gf
from isaacsim.sensors.camera import Camera
from isaacsim.core.utils.rotations import euler_angles_to_quat
import omni.ui as ui

import sim_config as config
import assets


class MountedCamera:
    def __init__(self, stage, parent_path, name, offset, rot_xyz_deg, window_title):
        """Creates the prims. Must run before world.reset().
        parent_path     prim the camera is mounted on (tool link, or a frame on the rig)
        offset          housing position in the parent frame [m]
        rot_xyz_deg     housing rotation in the parent frame [deg]"""
        self.stage = stage
        self.parent_path = parent_path
        self.window_title = window_title

        # housing: the camera STL as a child of the parent, so it moves with it
        body_path = f"{parent_path}/{name}"
        camera_usd = assets.stl_to_usd(config.CAM_STL)
        assets.make_frame(stage,
                          body_path,
                          translate=offset,
                          rot_xyz_deg=rot_xyz_deg)
        assets.place_usd(stage,
                         camera_usd,
                         f"{body_path}/geom",
                         scale=config.STL_SCALE)

        # sensor: at the lens, looking out of it; 2 mm in front so the housing is not in the image
        self.path = f"{body_path}/Camera"
        lens_position = np.asarray(config.CAM_LENS_OFFSET, dtype=float) + np.array([0.002, 0.0, 0.0])
        self.sensor = Camera(prim_path=self.path,
                             translation=lens_position,
                             orientation=euler_angles_to_quat(np.asarray(config.CAM_SENSOR_ROT, dtype=float), degrees=True),
                             frequency=config.CAM_HZ,
                             resolution=config.CAM_RES)
        self.window = None
        print(f"  camera '{name}' at {self.path}")

    # ---------------------------------------------------------------- directions
    def _direction_in_parent(self, direction_in_camera):
        """Rotates a direction given in the camera prim's frame into the parent prim's frame."""
        time = Usd.TimeCode.Default()
        camera_to_world = UsdGeom.Xformable(self.stage.GetPrimAtPath(self.path)).ComputeLocalToWorldTransform(time)
        parent_to_world = UsdGeom.Xformable(self.stage.GetPrimAtPath(self.parent_path)).ComputeLocalToWorldTransform(time)
        camera_to_parent = camera_to_world * parent_to_world.GetInverse()
        direction = np.array(camera_to_parent.TransformDir(Gf.Vec3d(*direction_in_camera)), dtype=float)
        return direction / np.linalg.norm(direction)

    def axis_in_parent(self):
        return self._direction_in_parent(config.CAM_FORWARD_IN_CAMERA)

    def up_in_parent(self):
        return self._direction_in_parent(config.CAM_UP_IN_CAMERA)

    # ---------------------------------------------------------------- runtime
    def initialize(self, hfov_deg, show_window):
        """Call after world.reset(): starts rendering, sets field of view and clipping, opens a window."""
        self.sensor.initialize()
        self.sensor.set_clipping_range(0.02, 500.0)
        aperture_mm = self.sensor.get_horizontal_aperture()
        self.sensor.set_focal_length(aperture_mm / (2.0 * np.tan(np.radians(hfov_deg) / 2.0)))

        if show_window:
            from omni.kit.viewport.utility import create_viewport_window
            self.window = create_viewport_window(self.window_title,
                                                 width=config.CAM_RES[0] // 2,
                                                 height=config.CAM_RES[1] // 2)
            self.window.viewport_api.set_active_camera(self.path)

    def read(self):
        """Latest RGB image (HxWx3 uint8) or None if nothing has been rendered yet."""
        rgba = self.sensor.get_rgba()
        if rgba is None or rgba.size == 0:
            return None
        return rgba[..., :3]


# ---------------------------------------------------------------------------- the two cameras we use
def make_tool_camera(ctx):
    return MountedCamera(ctx.stage,
                         parent_path=(ctx.tool_path if config.TOOL_CAM_LINK is None
                                      else f"{ctx.arm_root}/{config.TOOL_CAM_LINK}"),
                         name="ToolCamera",
                         offset=config.TOOL_CAM_OFFSET,
                         rot_xyz_deg=config.TOOL_CAM_ROT,
                         window_title="ToolCam")


def make_rig_camera(ctx):
    assets.make_frame(ctx.stage,
                      "/World/Rig/CameraMount",
                      translate=config.RIG_CAM_POS,
                      rot_xyz_deg=config.RIG_CAM_ROT)
    return MountedCamera(ctx.stage,
                         parent_path="/World/Rig/CameraMount",
                         name="RigCamera",
                         offset=(0, 0, 0),
                         rot_xyz_deg=(0, 0, 0),
                         window_title="RigCam")

def dock_camera_windows(titles, next_to="Console"):
    """Docks the camera windows as tabs in the same area as `next_to`, side by side.
    Runs on the next app update, because a window can only be docked after it has been drawn once."""
    import omni.kit.app

    def do_dock(_event):
        anchor = ui.Workspace.get_window(next_to)
        previous = None
        for title in titles:
            window = ui.Workspace.get_window(title)
            if window is None or anchor is None:
                continue
            if previous is None:
                window.dock_in(anchor, ui.DockPosition.SAME)           # first: a tab next to Console
            else:
                window.dock_in(previous, ui.DockPosition.RIGHT, 0.5)   # next ones: to the right of the previous
            previous = window
        global _dock_subscription
        _dock_subscription = None                                      # one-shot

    global _dock_subscription
    _dock_subscription = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(do_dock)


_dock_subscription = None