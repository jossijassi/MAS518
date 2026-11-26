"""Moves the arm's tooltip to a world position using Isaac Sim's own IK (Lula).

    mover = ArmMover(ctx, world)
    mover.initialize()                      # after world.reset()
    mover.move_tooltip_to((x, y, z))        # every frame (or whenever the target changes)
    mover.tooltip_position()                # where the tooltip actually is, from physics

What Lula needs per robot (both are found in the robot folder, see robots.py):
    the URDF                 the joint structure
    robot_description.yaml   which joints are controlled and the default pose; generated from the
                             URDF by robots.write_lula_description() if it does not exist

The solver returns joint targets that put the tooltip at the requested position; the position
drives then move the joints there. Orientation is left free unless you pass one, so the arm picks
whatever wrist pose is closest to the current one."""
import numpy as np
from isaacsim.core.prims import XFormPrim
from isaacsim.core.utils.extensions import enable_extension

import sim_config as config
from robots import write_lula_description



def rotation_from_quaternion(quaternion_wxyz):
    """3x3 rotation matrix from a [w, x, y, z] quaternion."""
    w, x, y, z = quaternion_wxyz
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
                     [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)]])


class ArmMover:
    def __init__(self, ctx, world):
        self.robot, self.spec, self.world = ctx.arm, ctx.spec, world
        self.robot_root_path, self.tool_link_path = ctx.arm_root, ctx.tool_path
        # Lula reads a URDF. A URDF robot uses its own; an Isaac USD asset needs kinematics_urdf in the YAML
        self.urdf_path = self.spec.kinematics_urdf or (self.spec.usd if self.spec.usd.endswith(".urdf") else None)
        if self.urdf_path is None:
            raise ValueError("ArmMover needs a URDF for the IK: set kinematics_urdf in the robot YAML "
                             "(export one from the USD asset with isaacsim.asset.exporter.urdf)")
        self.description_path = write_lula_description(self.spec)     # creates the yaml if missing
        self.last_success = True

    def initialize(self):
        """After world.reset(): drive gains, the solver, and the physics handle for the tooltip."""
        robot = self.robot
        robot.initialize()
        self.drives = robot.get_articulation_controller()
        if "kp" in self.spec.control:
            self.drives.set_gains(kps=np.full(robot.num_dof, self.spec.control["kp"]),
                                  kds=np.full(robot.num_dof, self.spec.control.get("kd", self.spec.control["kp"] / 10)))
        # start the arm in its home pose: set the joint angles directly (no swing from zero),
        # and make the drives hold that pose until the first IK target arrives
        home_positions = np.asarray(self.spec.home, dtype=float)
        robot.set_joint_positions(home_positions)
        robot.set_joint_velocities(np.zeros_like(home_positions))
        self.drives.apply_action(self._home_action())

        enable_extension("isaacsim.robot_motion.motion_generation")
        from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver, ArticulationKinematicsSolver
        self.kinematics = LulaKinematicsSolver(robot_description_path=self.description_path,
                                               urdf_path=self.urdf_path)
        self.solver = ArticulationKinematicsSolver(robot, self.kinematics, self.spec.tool_link)

        # tell the solver where the robot's base is in the world
        base_xform = XFormPrim(self.robot_root_path)
        base_xform.initialize()
        base_positions, base_orientations = base_xform.get_world_poses()
        self.kinematics.set_robot_base_pose(np.asarray(base_positions[0]), np.asarray(base_orientations[0]))

        self.tool_xform = XFormPrim(self.tool_link_path)
        self.tool_xform.initialize()
        print(f"{self.spec.name}: Lula IK ready, tool link {self.spec.tool_link}, "
              f"dofs {list(robot.dof_names)}")

    def _home_action(self):
        from isaacsim.core.utils.types import ArticulationAction
        return ArticulationAction(joint_positions=np.asarray(self.spec.home, dtype=float))

    # ---------------------------------------------------------------- commands
    def move_tooltip_to(self, position, orientation_wxyz=None):
        """Solve IK for the tooltip at `position` (world, meters) and command the joints there.
        orientation_wxyz: optional world orientation of the tool link; None = free.
        Returns True if the solver found a solution."""
        action, success = self.solver.compute_inverse_kinematics(
            target_position=np.asarray(position, dtype=float),
            target_orientation=None if orientation_wxyz is None else np.asarray(orientation_wxyz, dtype=float))
        self.last_success = bool(success)
        if success:
            self.drives.apply_action(action)
        return self.last_success

    def go_home(self):
        self.drives.apply_action(self._home_action())

    def move_joints_to(self, joint_positions_rad):
        """Commands the joints directly (one value per dof, in dof order). No IK involved."""
        from isaacsim.core.utils.types import ArticulationAction
        self.drives.apply_action(ArticulationAction(joint_positions=np.asarray(joint_positions_rad, dtype=float)))
    # ---------------------------------------------------------------- readouts
    def tooltip_position(self):
        """World position of the tool link origin, from physics."""
        positions, _ = self.tool_xform.get_world_poses()
        return np.asarray(positions[0], dtype=float)

    def tooltip_pose(self):
        """(position, 3x3 rotation) of the tool link, from physics."""
        positions, quaternions = self.tool_xform.get_world_poses()
        return np.asarray(positions[0], dtype=float), rotation_from_quaternion(np.asarray(quaternions[0], dtype=float))

    def joint_positions(self):
        return np.asarray(self.robot.get_joint_positions(), dtype=float)
