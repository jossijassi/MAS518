"""Forward and inverse kinematics of the arm, built from the joints in the robot's USD file.

Why this exists
    PhysX can give us the Jacobian, but only at the pose the arm is in *right now*. An IK built on
    that can take one small step per frame and easily gets stuck. With our own forward kinematics
    we can iterate the IK to convergence every frame, start it from the previous solution (so the
    arm stays on one consistent branch), and know when a target pose is out of reach.

Joint convention (this is how PhysX / UsdPhysics define a joint)
    A joint connects body0 (parent) and body1 (child). It has a frame in each body:
        J0 = (localPos0, localRot0) expressed in body0
        J1 = (localPos1, localRot1) expressed in body1
    At joint angle 0 the two frames coincide. A revolute joint rotates J1 about one axis of J0.
    So the child's pose follows from the parent's pose as
        T_child = T_parent · T(J0) · Rot_axis(angle) · T(J1)^-1
    A fixed joint is the same with angle = 0 and no axis.

All transforms are 4x4 homogeneous matrices, world frame unless stated, meters and radians."""
import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics


# ------------------------------------------------------------------ small transform helpers
def transform_from_pos_quat(position, quaternion):
    """4x4 transform from a position (3,) and a Gf quaternion (real part + imaginary vector)."""
    w = quaternion.GetReal()
    x, y, z = quaternion.GetImaginary()
    rotation = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
                         [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                         [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)]])
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = [position[0], position[1], position[2]]
    return transform


def rotation_about_axis(axis_name, angle):
    """4x4 pure rotation of `angle` radians about the local X, Y or Z axis."""
    c, s = np.cos(angle), np.sin(angle)
    transform = np.eye(4)
    if axis_name == "X":
        transform[:3, :3] = [[1, 0, 0], [0, c, -s], [0, s, c]]
    elif axis_name == "Y":
        transform[:3, :3] = [[c, 0, s], [0, 1, 0], [-s, 0, c]]
    else:
        transform[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    return transform


def invert_transform(transform):
    """Inverse of a rigid 4x4 transform (transpose the rotation, negate the translation)."""
    rotation_t = transform[:3, :3].T
    inverse = np.eye(4)
    inverse[:3, :3] = rotation_t
    inverse[:3, 3] = -rotation_t @ transform[:3, 3]
    return inverse


def rotation_error_vector(rotation_target, rotation_current):
    """Rotation vector (axis * angle, radians) that turns rotation_current into rotation_target."""
    delta = rotation_target @ rotation_current.T
    angle = np.arccos(np.clip((np.trace(delta) - 1) / 2, -1.0, 1.0))
    if angle < 1e-9:
        return np.zeros(3), 0.0
    axis_times_two_sin = np.array([delta[2, 1] - delta[1, 2],
                                   delta[0, 2] - delta[2, 0],
                                   delta[1, 0] - delta[0, 1]])
    return axis_times_two_sin * angle / (2 * np.sin(angle)), angle


# ------------------------------------------------------------------ the kinematic chain
class KinematicChain:
    """Base body -> joints -> tool body, read from the USD stage."""

    def __init__(self, stage, robot_root_path, tool_body_path, dof_names):
        """
        robot_root_path  prim under which all joints of the robot live
        tool_body_path   prim of the tool link (end of the chain)
        dof_names        joint names in the order the articulation reports them (Robot.dof_names);
                         this fixes the order of the joint vector q used everywhere
        """
        self.num_dofs = len(dof_names)

        # 1. collect every joint, keyed by the child body it drives
        joint_by_child_body = {}
        for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_root_path)):
            if not prim.IsA(UsdPhysics.Joint):
                continue
            joint = UsdPhysics.Joint(prim)
            parent_targets = joint.GetBody0Rel().GetTargets()
            child_targets = joint.GetBody1Rel().GetTargets()
            if not child_targets:
                continue
            frame_in_parent = transform_from_pos_quat(joint.GetLocalPos0Attr().Get(), joint.GetLocalRot0Attr().Get())
            frame_in_child = transform_from_pos_quat(joint.GetLocalPos1Attr().Get(), joint.GetLocalRot1Attr().Get())
            axis_name = None
            if prim.IsA(UsdPhysics.RevoluteJoint):
                axis_name = UsdPhysics.RevoluteJoint(prim).GetAxisAttr().Get() or "X"
            joint_by_child_body[str(child_targets[0])] = {
                "name": prim.GetName(),
                "parent_body": str(parent_targets[0]) if parent_targets else None,
                "frame_in_parent": frame_in_parent,
                "child_frame_inverse": invert_transform(frame_in_child),
                "axis": axis_name,                               # None for fixed joints
            }

        # 2. walk from the tool body up to the base, then reverse so the chain reads base -> tool
        chain = []
        body = tool_body_path
        while body in joint_by_child_body and joint_by_child_body[body]["parent_body"] is not None:
            joint = joint_by_child_body[body]
            chain.append(joint)
            body = joint["parent_body"]
        chain.reverse()
        self.base_body_path = body
        self.joints = chain

        # 3. which entry of q each revolute joint reads (fixed joints: None)
        self.q_index_of_joint = []
        for joint in chain:
            if joint["axis"] is None:
                self.q_index_of_joint.append(None)
            elif joint["name"] in dof_names:
                self.q_index_of_joint.append(dof_names.index(joint["name"]))
            else:
                raise ValueError(f"joint '{joint['name']}' is in the chain but not in dof_names {dof_names}")

        # 4. world pose of the base body (static: the arm is bolted to the rig)
        base_xform = UsdGeom.Xformable(stage.GetPrimAtPath(self.base_body_path))
        gf_matrix = base_xform.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        self.base_transform = np.array(gf_matrix).T                 # Gf matrices are row-vector convention

        num_revolute = sum(1 for joint in chain if joint["axis"] is not None)
        print(f"  kinematic chain: {self.base_body_path} -> {len(chain)} joints "
              f"({num_revolute} revolute) -> {tool_body_path}")

    # ---------- forward kinematics ----------
    def tool_transform(self, q):
        """World pose (4x4) of the tool body for joint vector q."""
        transform = self.base_transform.copy()
        for joint, q_index in zip(self.joints, self.q_index_of_joint):
            transform = transform @ joint["frame_in_parent"]
            if joint["axis"] is not None:
                transform = transform @ rotation_about_axis(joint["axis"], q[q_index])
            transform = transform @ joint["child_frame_inverse"]
        return transform

    def jacobian(self, q, step=1e-6):
        """6 x n Jacobian of the tool [linear velocity; angular velocity] per joint rate, world frame.
        Computed numerically: move each joint a tiny bit and see how the tool pose changes."""
        pose_now = self.tool_transform(q)
        jacobian = np.zeros((6, self.num_dofs))
        for joint_index in range(self.num_dofs):
            q_moved = q.copy()
            q_moved[joint_index] += step
            pose_moved = self.tool_transform(q_moved)
            jacobian[:3, joint_index] = (pose_moved[:3, 3] - pose_now[:3, 3]) / step
            rotation_delta, _ = rotation_error_vector(pose_moved[:3, :3], pose_now[:3, :3])
            jacobian[3:, joint_index] = rotation_delta / step
        return jacobian

    # ---------- limits (the USD joints carry them, but the articulation reports them in dof order) ----------
    def set_joint_limits(self, q_lower, q_upper, q_velocity_limit):
        self.q_lower = np.asarray(q_lower, dtype=float)
        self.q_upper = np.asarray(q_upper, dtype=float)
        self.q_velocity_limit = np.asarray(q_velocity_limit, dtype=float)

    # ---------- inverse kinematics (same interface as urdf_kinematics.UrdfChain) ----------
    def solve_ik(self, target_transform, q_seed,
                 max_iterations=50, position_tolerance=1e-3, rotation_tolerance=2e-3,
                 damping=0.05, rotation_weight=1.0):
        """Joint vector that puts the tool at target_transform (full position + orientation).

        Damped least squares, iterated from q_seed until the pose error is below the tolerances.
        Returns (q, converged, position_error [m], rotation_error [rad]).
        Not converged means the pose is out of reach (or blocked by joint limits) - the caller
        decides what to do with that; q is then the best effort."""
        q_lower, q_upper = self.q_lower, self.q_upper
        q = np.clip(np.asarray(q_seed, dtype=float).copy(), q_lower, q_upper)
        identity6 = np.eye(6)
        for _ in range(max_iterations + 1):
            pose = self.tool_transform(q)
            position_error = target_transform[:3, 3] - pose[:3, 3]
            rotation_error, rotation_angle = rotation_error_vector(target_transform[:3, :3], pose[:3, :3])
            position_distance = np.linalg.norm(position_error)
            if position_distance < position_tolerance and rotation_angle < rotation_tolerance:
                return q, True, position_distance, rotation_angle

            # one Gauss-Newton step with damping (robust near singularities)
            task_error = np.r_[position_error, rotation_weight * rotation_error]
            jacobian = self.jacobian(q)
            jacobian[3:] *= rotation_weight
            normal_matrix = jacobian @ jacobian.T + damping ** 2 * identity6
            delta_q = jacobian.T @ np.linalg.solve(normal_matrix, task_error)

            step_size = np.linalg.norm(delta_q)
            if step_size > 0.5:                                 # keep each step small enough for the linearisation
                delta_q *= 0.5 / step_size
            q = np.clip(q + delta_q, q_lower, q_upper)

        return q, False, position_distance, rotation_angle

    def solve_ik_multi_seed(self, target_transform, seeds, **kwargs):
        """Tries several seeds and returns the best (q, converged, position_error, rotation_error).
        Stops at the first seed that converges, so put the 'continuity' seed first."""
        best = None
        for seed in seeds:
            result = self.solve_ik(target_transform, seed, **kwargs)
            cost = result[2] + 0.3 * result[3]
            if best is None or cost < best[0]:
                best = (cost, result)
            if result[1]:
                break
        return best[1]