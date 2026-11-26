"""Forward and inverse kinematics of a serial arm, read from its URDF.

No Isaac Sim dependency: this module runs with plain python, can be unit-tested on its own, and
is what a ROS 2 node would use as well. The simulation uses the same URDF to build the robot, so
the model here and the robot in the scene are guaranteed to be the same machine.

URDF model (what we read)
    <link name="...">                      a rigid body
    <joint name="..." type="revolute|continuous|prismatic|fixed">
        <parent link="..."/> <child link="..."/>
        <origin xyz="x y z" rpy="r p y"/>  pose of the joint frame in the parent link frame
        <axis xyz="..."/>                  motion axis in the joint frame (revolute: rotation axis)
        <limit lower=".." upper=".." velocity=".."/>
    Pose of the child link = pose of the parent link · origin · Motion(axis, q)

Conventions
    q                joint vector, one entry per movable joint, in the order given by joint_names
    transforms       4x4 homogeneous matrices; the base link is the origin of this model.
                     The caller places the base in the world (base_transform).
    angles           radians, lengths meters"""
import xml.etree.ElementTree as ElementTree
import numpy as np


# ------------------------------------------------------------------ transform helpers
def rotation_from_rpy(roll, pitch, yaw):
    """3x3 rotation from URDF roll-pitch-yaw (rotate about x, then y, then z - fixed axes)."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rotation_x = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    rotation_y = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rotation_z = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rotation_z @ rotation_y @ rotation_x


def transform_from_xyz_rpy(xyz, rpy):
    """4x4 transform from a URDF <origin>."""
    transform = np.eye(4)
    transform[:3, :3] = rotation_from_rpy(*rpy)
    transform[:3, 3] = xyz
    return transform


def rotation_about_axis(axis, angle):
    """3x3 rotation of `angle` radians about the unit vector `axis` (Rodrigues' formula)."""
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    cross_matrix = np.array([[0, -axis[2], axis[1]],
                             [axis[2], 0, -axis[0]],
                             [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(angle) * cross_matrix + (1 - np.cos(angle)) * cross_matrix @ cross_matrix


def rotation_error_vector(rotation_target, rotation_current):
    """Rotation vector (axis * angle) that turns rotation_current into rotation_target, and the angle."""
    delta = rotation_target @ rotation_current.T
    angle = np.arccos(np.clip((np.trace(delta) - 1) / 2, -1.0, 1.0))
    if angle < 1e-9:
        return np.zeros(3), 0.0
    axis_times_two_sin = np.array([delta[2, 1] - delta[1, 2],
                                   delta[0, 2] - delta[2, 0],
                                   delta[1, 0] - delta[0, 1]])
    return axis_times_two_sin * angle / (2 * np.sin(angle)), angle


# ------------------------------------------------------------------ the chain
class UrdfChain:
    """Kinematic chain from a base link to a tool link, read from a URDF file."""

    def __init__(self, urdf_path, tool_link, base_link=None):
        """
        urdf_path   the .urdf file
        tool_link   name of the link we control (end of the chain)
        base_link   name of the link the chain starts from; None = the root of the URDF
        """
        robot = ElementTree.parse(urdf_path).getroot()
        self.robot_name = robot.get("name", "robot")

        # 1. read every joint, keyed by its child link
        joint_by_child = {}
        for joint_element in robot.findall("joint"):
            origin = joint_element.find("origin")
            xyz = [float(v) for v in (origin.get("xyz", "0 0 0") if origin is not None else "0 0 0").split()]
            rpy = [float(v) for v in (origin.get("rpy", "0 0 0") if origin is not None else "0 0 0").split()]
            axis_element = joint_element.find("axis")
            axis = [float(v) for v in (axis_element.get("xyz", "1 0 0") if axis_element is not None else "1 0 0").split()]
            limit = joint_element.find("limit")
            joint_type = joint_element.get("type")
            joint_by_child[joint_element.find("child").get("link")] = {
                "name": joint_element.get("name"),
                "type": joint_type,
                "parent": joint_element.find("parent").get("link"),
                "origin": transform_from_xyz_rpy(xyz, rpy),
                "axis": np.asarray(axis, dtype=float),
                "lower": float(limit.get("lower", -np.pi)) if limit is not None else -np.pi,
                "upper": float(limit.get("upper", np.pi)) if limit is not None else np.pi,
                "velocity": float(limit.get("velocity", 1.0)) if limit is not None else 1.0,
            }
        if tool_link not in joint_by_child:
            raise ValueError(f"tool link '{tool_link}' not found in {urdf_path} "
                             f"(links with a parent joint: {sorted(joint_by_child)})")

        # 2. walk from the tool link up to the base, then reverse: base -> tool
        chain = []
        link = tool_link
        while link in joint_by_child and link != base_link:
            joint = joint_by_child[link]
            chain.append(joint)
            link = joint["parent"]
        chain.reverse()
        self.base_link = link
        self.tool_link = tool_link
        self.joints = chain

        # 3. the movable joints are the entries of q, in chain order
        self.movable = [joint for joint in chain if joint["type"] in ("revolute", "continuous", "prismatic")]
        self.joint_names = [joint["name"] for joint in self.movable]
        self.num_dofs = len(self.movable)
        for joint in self.movable:                              # "continuous" joints have no limit
            if joint["type"] == "continuous":
                joint["lower"], joint["upper"] = -2 * np.pi, 2 * np.pi
        self.q_lower = np.array([joint["lower"] for joint in self.movable])
        self.q_upper = np.array([joint["upper"] for joint in self.movable])
        self.q_velocity_limit = np.array([joint["velocity"] for joint in self.movable])

        self.base_transform = np.eye(4)                         # where the base link is in the world

    def set_base_transform(self, transform):
        """World pose (4x4) of the base link - the arm's mount."""
        self.base_transform = np.asarray(transform, dtype=float)

    def reorder_to(self, joint_names):
        """Use another joint order for q (e.g. the one the simulator reports). Must be the same set."""
        if sorted(joint_names) != sorted(self.joint_names):
            raise ValueError(f"joint sets differ: {joint_names} vs {self.joint_names}")
        # _q_index[i] = where chain joint i sits in the new q vector
        self._q_index = [list(joint_names).index(name) for name in self.joint_names]
        self.joint_names = list(joint_names)
        self.q_lower = self._reordered(self.q_lower)
        self.q_upper = self._reordered(self.q_upper)
        self.q_velocity_limit = self._reordered(self.q_velocity_limit)

    def _reordered(self, values_in_chain_order):
        out = np.zeros_like(values_in_chain_order)
        for chain_index, q_index in enumerate(self._q_index):
            out[q_index] = values_in_chain_order[chain_index]
        return out

    def _q_in_chain_order(self, q):
        if not hasattr(self, "_q_index"):
            return q
        return np.array([q[q_index] for q_index in self._q_index])

    # ---------- forward kinematics ----------
    def link_transforms(self, q):
        """World pose of every link along the chain (list, base first, tool last)."""
        q_chain = self._q_in_chain_order(np.asarray(q, dtype=float))
        transform = self.base_transform.copy()
        poses = [transform.copy()]
        movable_index = 0
        for joint in self.joints:
            transform = transform @ joint["origin"]
            if joint["type"] in ("revolute", "continuous"):
                motion = np.eye(4)
                motion[:3, :3] = rotation_about_axis(joint["axis"], q_chain[movable_index])
                transform = transform @ motion
                movable_index += 1
            elif joint["type"] == "prismatic":
                motion = np.eye(4)
                motion[:3, 3] = joint["axis"] / np.linalg.norm(joint["axis"]) * q_chain[movable_index]
                transform = transform @ motion
                movable_index += 1
            poses.append(transform.copy())
        return poses

    def tool_transform(self, q):
        """World pose (4x4) of the tool link for joint vector q."""
        return self.link_transforms(q)[-1]

    def jacobian(self, q):
        """6 x n Jacobian [linear; angular] of the tool, world frame, by the geometric method:
        a revolute joint with world axis a at world point p moves the tool at t by a x (t - p)."""
        poses = self.link_transforms(q)
        tool_position = poses[-1][:3, 3]
        jacobian = np.zeros((6, self.num_dofs))
        movable_index = 0
        for joint, pose_before_joint in zip(self.joints, poses[:-1]):
            if joint["type"] not in ("revolute", "continuous", "prismatic"):
                continue
            joint_frame = pose_before_joint @ joint["origin"]
            axis_world = joint_frame[:3, :3] @ (joint["axis"] / np.linalg.norm(joint["axis"]))
            column = self._q_index[movable_index] if hasattr(self, "_q_index") else movable_index
            if joint["type"] == "prismatic":
                jacobian[:3, column] = axis_world
            else:
                jacobian[:3, column] = np.cross(axis_world, tool_position - joint_frame[:3, 3])
                jacobian[3:, column] = axis_world
            movable_index += 1
        return jacobian

    # ---------- inverse kinematics ----------
    def solve_ik(self, target_transform, q_seed, max_iterations=50,
                 position_tolerance=1e-3, rotation_tolerance=2e-3, damping=0.05, rotation_weight=1.0):
        """Joint vector that puts the tool at target_transform (position + orientation).
        Damped least squares iterated from q_seed. Returns (q, converged, position_error, rotation_error)."""
        q = np.clip(np.asarray(q_seed, dtype=float).copy(), self.q_lower, self.q_upper)
        identity6 = np.eye(6)
        for _ in range(max_iterations + 1):
            pose = self.tool_transform(q)
            position_error = target_transform[:3, 3] - pose[:3, 3]
            rotation_error, rotation_angle = rotation_error_vector(target_transform[:3, :3], pose[:3, :3])
            position_distance = np.linalg.norm(position_error)
            if position_distance < position_tolerance and rotation_angle < rotation_tolerance:
                return q, True, position_distance, rotation_angle

            task_error = np.r_[position_error, rotation_weight * rotation_error]
            jacobian = self.jacobian(q)
            jacobian[3:] *= rotation_weight
            delta_q = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + damping ** 2 * identity6, task_error)
            step_size = np.linalg.norm(delta_q)
            if step_size > 0.5:                                 # keep each step inside the linear range
                delta_q *= 0.5 / step_size
            q = np.clip(q + delta_q, self.q_lower, self.q_upper)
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
