"""Keeps track of the clamps: on the shelf, held by the tool, or mounted on a riser part.

A clamp is a dynamic rigid body while it lies on the shelf. When the arm grasps it we make it
kinematic and move it with the tool every frame; when it is mounted we move it with the riser part
instead. This "follow the carrier" approach is robust: no physics joints are created at run time.

    clamps = ClampInventory(stage, clamp_paths)
    clamps.next_on_shelf()                      -> path of the next clamp to pick, or None
    clamps.grasp(path, tool_xform)              -> clamp now follows the tool
    clamps.mount(path, riser_part_path)         -> clamp now follows that riser part
    clamps.update()                             -> every frame: move the carried / mounted clamps"""
import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics, Gf
from isaacsim.core.prims import XFormPrim

import sim_config as config


def rotation_from_quaternion(quaternion_wxyz):
    w, x, y, z = quaternion_wxyz
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
                     [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)]])


def quaternion_from_rotation(rotation):
    """[w, x, y, z] from a 3x3 rotation matrix."""
    trace = np.trace(rotation)
    if trace > 0:
        s = 2.0 * np.sqrt(trace + 1.0)
        return np.array([0.25 * s, (rotation[2, 1] - rotation[1, 2]) / s,
                         (rotation[0, 2] - rotation[2, 0]) / s, (rotation[1, 0] - rotation[0, 1]) / s])
    i = int(np.argmax(np.diag(rotation)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * np.sqrt(1.0 + rotation[i, i] - rotation[j, j] - rotation[k, k])
    quaternion = np.zeros(4)
    quaternion[0] = (rotation[k, j] - rotation[j, k]) / s
    quaternion[1 + i] = 0.25 * s
    quaternion[1 + j] = (rotation[j, i] + rotation[i, j]) / s
    quaternion[1 + k] = (rotation[k, i] + rotation[i, k]) / s
    return quaternion


def pose_of(xform):
    """(position, rotation) of an XFormPrim from physics."""
    positions, quaternions = xform.get_world_poses()
    return np.asarray(positions[0], dtype=float), rotation_from_quaternion(np.asarray(quaternions[0], dtype=float))


def relative_pose(carrier_position, carrier_rotation, follower_position, follower_rotation):
    """Pose of the follower expressed in the carrier's frame."""
    offset = carrier_rotation.T @ (follower_position - carrier_position)
    rotation = carrier_rotation.T @ follower_rotation
    return offset, rotation


class ClampInventory:
    def __init__(self, stage, clamp_paths):
        self.stage = stage
        self.on_shelf = list(clamp_paths)          # in pick order
        self.carried = None                        # (clamp path, offset, rotation) relative to the tool
        self.mounted = []                          # (clamp path, part path, offset, rotation)
        self.xforms = {}                           # path -> XFormPrim, created after physics starts

    def initialize(self):
        """After world.reset(): physics handles for every clamp."""
        for path in self.on_shelf:
            self.xforms[path] = XFormPrim(path)
            self.xforms[path].initialize()

    # ---------------------------------------------------------------- queries
    def next_on_shelf(self):
        """The clamp the arm should pick next (known shelf slots for now; later: from the camera)."""
        return self.on_shelf[0] if self.on_shelf else None

    def clamp_position(self, path):
        return pose_of(self.xforms[path])[0]

    # ---------------------------------------------------------------- state changes
    def _set_kinematic(self, path, kinematic):
        """Kinematic = we move it; dynamic = physics moves it."""
        prim = self.stage.GetPrimAtPath(path)
        UsdPhysics.RigidBodyAPI(prim).GetKinematicEnabledAttr().Set(kinematic)

    def grasp(self, path, tool_xform):
        """The clamp now follows the tool, keeping the relative pose it has at this moment."""
        self.on_shelf.remove(path)
        self._set_kinematic(path, True)
        tool_position, tool_rotation = pose_of(tool_xform)
        clamp_position, clamp_rotation = pose_of(self.xforms[path])
        offset, rotation = relative_pose(tool_position, tool_rotation, clamp_position, clamp_rotation)
        self.carried = (path, offset, rotation, tool_xform)
        print(f"  clamp {path.split('/')[-1]} grasped")

    def mount(self, path, riser_part_path):
        """The carried clamp is released and now follows the riser part."""
        if self.carried is None or self.carried[0] != path:
            raise ValueError("mount: that clamp is not being carried")
        part_xform = XFormPrim(riser_part_path)
        part_xform.initialize()
        part_position, part_rotation = pose_of(part_xform)
        clamp_position, clamp_rotation = pose_of(self.xforms[path])
        offset, rotation = relative_pose(part_position, part_rotation, clamp_position, clamp_rotation)
        self.mounted.append((path, part_xform, offset, rotation))
        self.carried = None
        print(f"  clamp {path.split('/')[-1]} mounted on {riser_part_path.split('/')[-1]}")

    # ---------------------------------------------------------------- per frame
    def update(self):
        """Moves the carried clamp with the tool and the mounted clamps with their riser parts."""
        followers = []
        if self.carried is not None:
            path, offset, rotation, carrier_xform = self.carried
            followers.append((path, carrier_xform, offset, rotation))
        followers += self.mounted
        for path, carrier_xform, offset, rotation in followers:
            carrier_position, carrier_rotation = pose_of(carrier_xform)
            position = carrier_position + carrier_rotation @ offset
            quaternion = quaternion_from_rotation(carrier_rotation @ rotation)
            self.xforms[path].set_world_poses(positions=np.array([position]), orientations=np.array([quaternion]))
