"""Arm controller: decides where the tool should be, solves the joint angles for it (IK from the
robot's URDF), and moves the joints there within speed and acceleration limits.

Structure (top-down)
    step()                  once per frame: pick a goal for the current mode and task state
    goal_*()                pure geometry: where the TOOL CENTER POINT should be and which way it points
    orientation_from_aim()  turn "point this way" into a full rotation matrix (roll fixed by tool_up)
    command_pose()          IK for the pose, then move the joints toward the solution with limits
    UrdfChain               FK / IK model from the URDF (urdf_kinematics.py)

Terms
    tool link       the robot link we control (tool0: the flange)
    tool axis       unit vector in the tool link frame that is the "head" / approach direction.
                    Taken from the tool camera's view direction when one is mounted (set_tool_frame).
    tool up         unit vector in the tool link frame that should stay up in the world; fixes the roll.
    TCP             tool center point: the point we position, TCP_OFFSET along the tool axis from the
                    tool link origin (the clamp's contact point / the camera lens).
    standby pose    a fixed world pose the arm waits in when it has nothing to do.

All poses are world frame (origin = well center at deck level), meters, radians."""
from types import SimpleNamespace
import numpy as np
from pxr import Usd, UsdGeom
from isaacsim.core.prims import XFormPrim
from isaacsim.core.utils.types import ArticulationAction

import sim_config as config
from urdf_kinematics import UrdfChain, rotation_error_vector
from kinematics import KinematicChain as UsdChain


def rotation_from_quaternion(quaternion_wxyz):
    """3x3 rotation matrix from a [w, x, y, z] quaternion."""
    w, x, y, z = quaternion_wxyz
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
                     [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)]])


def unit(vector):
    return np.asarray(vector, dtype=float) / (np.linalg.norm(vector) + 1e-12)


class ArmController:
    def __init__(self, ctx, world):
        self.robot, self.spec, self.world = ctx.arm, ctx.spec, world
        self.robot_root_path, self.tool_link_path, self.stage = ctx.arm_root, ctx.tool_path, ctx.stage
        self.riser_radius = ctx.riser_radius

        # the kinematic model. Two sources, same interface:
        #   URDF robot        -> read the URDF (urdf_kinematics.py); limits and speeds come from it
        #   Isaac USD asset   -> read the joints from the stage (kinematics.py); built in initialize()
        self.uses_urdf = self.spec.usd.endswith(".urdf")
        self.chain = UrdfChain(self.spec.usd, self.spec.tool_link) if self.uses_urdf else None

        # tool frame definition; set_tool_frame() overrides these from the camera
        self.tool_axis = unit(self.spec.task.get("tool_axis", [0, 0, 1]))
        self.tool_up = unit(self.spec.task.get("tool_up", [1, 0, 0]))
        self.tcp_offset = float(self.spec.task.get("tcp_offset", config.TCP_OFFSET))

        # motion state
        self.q_target = None                    # IK solution we are moving toward
        self.q_command = None                   # what was last sent to the drives
        self.joint_velocity = None              # of the command, for the acceleration limit
        self.seconds_on_target = 0.0            # for the clamp "attached" decision
        self.tool_track = []                    # (t, x, y, z) of the TCP, for drawing

        # diagnostics shown in the status line
        self.position_error = 0.0               # TCP distance to target [m], from physics
        self.aim_error_deg = 0.0                # angle between tool axis and aim [deg], from physics
        self.ik_converged = True
        self.ik_position_residual = 0.0         # IK's remaining errors after the last solve
        self.ik_rotation_residual = 0.0
        self.phase = "init"

    def set_tool_frame(self, tool_axis, tool_up):
        """Define the head direction and up direction of the tool (tool link frame), e.g. from the camera."""
        self.tool_axis = unit(tool_axis)
        up = np.asarray(tool_up, dtype=float)
        up -= (up @ self.tool_axis) * self.tool_axis           # make it perpendicular to the axis
        self.tool_up = unit(up)

    # ------------------------------------------------------------------ setup (after world.reset())
    def initialize(self):
        robot, spec = self.robot, self.spec
        robot.initialize()
        self.drives = robot.get_articulation_controller()
        if "kp" in spec.control:
            self.drives.set_gains(kps=np.full(robot.num_dof, spec.control["kp"]),
                                  kds=np.full(robot.num_dof, spec.control.get("kd", spec.control["kp"] / 10)))

        # joint order: use the simulator's, so q means the same thing everywhere
        dof_names = list(robot.dof_names)
        if self.uses_urdf:
            self.chain.reorder_to(dof_names)
        else:
            # Isaac asset: chain from the USD joints, limits from the articulation, speeds from the YAML
            self.chain = UsdChain(self.stage, self.robot_root_path, self.tool_link_path, dof_names)
            joint_limits = robot.dof_properties
            speeds_deg = spec.control.get("max_joint_vel_deg", [90.0] * robot.num_dof)
            self.chain.set_joint_limits(joint_limits["lower"], joint_limits["upper"], np.deg2rad(speeds_deg))
        self.q_lower, self.q_upper = self.chain.q_lower, self.chain.q_upper
        self.q_home = np.asarray(spec.home, dtype=float)
        assert len(self.q_home) == robot.num_dof, f"home_deg has {len(self.q_home)} values, robot has {robot.num_dof} dofs"
        outside = (self.q_home < self.q_lower) | (self.q_home > self.q_upper)
        if outside.any():
            print(f"  !! home_deg outside the joint limits for {[dof_names[i] for i in np.flatnonzero(outside)]}")
        print(f"{spec.name}: dofs {dof_names}")
        print(f"  limits [deg]: {np.round(np.degrees(self.q_lower))} -> {np.round(np.degrees(self.q_upper))}")

        # where the arm stands: world pose of the base link, read from the stage (the USD chain does this itself)
        if self.uses_urdf:
            base_prim = self.stage.GetPrimAtPath(f"{self.robot_root_path}/{self.chain.base_link}")
            if not base_prim.IsValid():
                base_prim = self.stage.GetPrimAtPath(self.robot_root_path)
            base_to_world = UsdGeom.Xformable(base_prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            self.chain.set_base_transform(np.array(base_to_world).T)    # Gf matrices are row-vector convention

        # speed limits: from the URDF (velocity) and config (acceleration)
        self.dt = self.world.get_physics_dt()
        self.max_joint_velocity = self.chain.q_velocity_limit * float(spec.control.get("speed_scale", 1.0))
        self.max_joint_acceleration = np.full(robot.num_dof, np.deg2rad(config.MAX_JOINT_ACC_DEG))

        # where the tool actually is, from physics, and a check that the model agrees with it
        self.tool_xform = XFormPrim(self.tool_link_path)
        self.tool_xform.initialize()
        self._check_model_against_physics()

        # start: command the home pose
        self.q_target = self.q_home.copy()
        self.q_command = self.joint_positions()
        self.joint_velocity = np.zeros(robot.num_dof)
        print(f"  tool axis {np.round(self.tool_axis, 2)}, tool up {np.round(self.tool_up, 2)}, "
              f"TCP offset {self.tcp_offset:.3f} m, joint speed limits {np.round(np.degrees(self.max_joint_velocity))} deg/s")

    def _check_model_against_physics(self):
        """The URDF model must agree with the robot in the scene, otherwise every IK solution is wrong."""
        q_now = self.joint_positions()
        model_pose = self.chain.tool_transform(q_now)
        physics_position, physics_rotation = self.tool_pose()
        position_gap = np.linalg.norm(model_pose[:3, 3] - physics_position)
        _, rotation_gap = rotation_error_vector(model_pose[:3, :3], physics_rotation)
        print(f"  kinematic model vs physics: position gap {position_gap * 1000:.1f} mm, "
              f"rotation gap {np.degrees(rotation_gap):.2f} deg")
        if position_gap > 0.01 or rotation_gap > np.radians(1.0):
            print("  !! model disagrees with the scene - check the base transform and the URDF import")

    # ------------------------------------------------------------------ reading state
    def joint_positions(self):
        return np.asarray(self.robot.get_joint_positions(), dtype=float)

    def tool_pose(self):
        """(position (3,), rotation 3x3) of the tool link in the world, from physics."""
        positions, quaternions = self.tool_xform.get_world_poses()
        return np.asarray(positions[0], dtype=float), rotation_from_quaternion(np.asarray(quaternions[0], dtype=float))

    def tcp_position(self):
        """World position of the tool center point, from physics."""
        position, rotation = self.tool_pose()
        return position + rotation @ (self.tool_axis * self.tcp_offset)

    def tool_pos(self):
        """For viz.py: the point that is drawn and trailed is the TCP."""
        return self.tcp_position()

    # ------------------------------------------------------------------ orientation
    def orientation_from_aim(self, aim_world):
        """Rotation of the tool link such that tool_axis points along aim_world and tool_up points as
        much upward (world +z) as possible. Both frames are built the same way, so the rotation that
        maps one onto the other is R_world · R_toolᵀ."""
        aim = unit(aim_world)
        world_up = np.array([0.0, 0.0, 1.0])
        if abs(aim @ world_up) > 0.99:                          # aiming straight up/down: use world x instead
            world_up = np.array([1.0, 0.0, 0.0])
        side_world = unit(np.cross(aim, world_up))
        up_world = np.cross(side_world, aim)
        frame_world = np.column_stack([aim, side_world, up_world])

        side_tool = unit(np.cross(self.tool_axis, self.tool_up))
        up_tool = np.cross(side_tool, self.tool_axis)
        frame_tool = np.column_stack([self.tool_axis, side_tool, up_tool])
        return frame_world @ frame_tool.T

    # ------------------------------------------------------------------ the control primitive
    def command_pose(self, tcp_target, aim_world):
        """Solve the joint angles that put the TCP at tcp_target pointing along aim_world, then move the
        joints toward that solution with velocity and acceleration limits. Updates the diagnostics."""
        rotation_target = self.orientation_from_aim(aim_world)
        target_transform = np.eye(4)
        target_transform[:3, :3] = rotation_target
        target_transform[:3, 3] = tcp_target - rotation_target @ (self.tool_axis * self.tcp_offset)

        # IK from several seeds: last solution (continuity) first, then home and the current pose
        seeds = [self.q_target, self.q_home, self.joint_positions()]
        q_solution, converged, self.ik_position_residual, self.ik_rotation_residual = \
            self.chain.solve_ik_multi_seed(target_transform, seeds, max_iterations=config.IK_MAX_ITER)
        self.ik_converged = converged
        if converged or config.IK_USE_BEST_EFFORT:
            self.q_target = q_solution

        self._move_joints_toward_target()

        # diagnostics from the real (physics) pose
        self.position_error = float(np.linalg.norm(tcp_target - self.tcp_position()))
        _, rotation_now = self.tool_pose()
        cosine = np.clip((rotation_now @ self.tool_axis) @ unit(aim_world), -1.0, 1.0)
        self.aim_error_deg = float(np.degrees(np.arccos(cosine)))

    def command_joints(self, q):
        """Move the joints toward a joint-space pose (same limiter, no IK)."""
        self.q_target = np.clip(np.asarray(q, dtype=float), self.q_lower, self.q_upper)
        self._move_joints_toward_target()
        self.position_error = 0.0
        self.aim_error_deg = 0.0
        self.ik_converged = True

    def _move_joints_toward_target(self):
        """Advance q_command one frame toward q_target with per-joint velocity and acceleration limits.
        The speed is also capped by the braking distance sqrt(2 * a * remaining), so the command
        decelerates in time and settles on the target instead of overshooting."""
        remaining = self.q_target - self.q_command
        braking_speed = np.sqrt(2.0 * self.max_joint_acceleration * np.abs(remaining))
        speed_limit = np.minimum(self.max_joint_velocity, braking_speed)
        wanted_velocity = np.clip(remaining / self.dt, -speed_limit, speed_limit)
        max_velocity_change = self.max_joint_acceleration * self.dt
        self.joint_velocity = np.clip(wanted_velocity,
                                      self.joint_velocity - max_velocity_change,
                                      self.joint_velocity + max_velocity_change)
        self.q_command = np.clip(self.q_command + self.joint_velocity * self.dt, self.q_lower, self.q_upper)
        self.drives.apply_action(ArticulationAction(joint_positions=self.q_command))

    # ------------------------------------------------------------------ goals (pure geometry)
    def radial_toward_base(self, riser_xy):
        """Unit vector in the xy-plane from the riser center toward the arm base."""
        return unit(np.array(config.ARM_POS[:2], dtype=float) - riser_xy)

    def goal_standby(self):
        position = np.asarray(config.STANDBY_POS, dtype=float)
        return position, np.asarray(config.STANDBY_LOOK, dtype=float) - position

    def goal_watch(self):
        position = np.asarray(config.WATCH_POS, dtype=float)
        return position, np.asarray(config.WATCH_LOOK, dtype=float) - position

    def goal_track(self, riser_xy):
        """TCP STANDOFF outside the riser surface on the base side, at TOOL_Z, aiming along TOOL_AIM."""
        radial = self.radial_toward_base(riser_xy)
        position = np.r_[riser_xy + radial * (self.riser_radius + config.STANDOFF), config.TOOL_Z]
        return position, np.asarray(config.TOOL_AIM, dtype=float)

    def goal_clamp(self, riser_xy, clamp_z, standoff):
        """TCP `standoff` outside the riser surface on the base side, at the clamp point height,
        aiming radially into the riser."""
        radial = self.radial_toward_base(riser_xy)
        position = np.r_[riser_xy + radial * (self.riser_radius + standoff), clamp_z]
        aim = np.r_[-radial, 0.0] if config.CLAMP_AIM == "radial" else np.asarray(config.TOOL_AIM, dtype=float)
        return position, aim

    @staticmethod
    def riser_xy_to_use(estimate_xy, predicted_path):
        """The riser position to act on: the estimate, or LEAD_SEC ahead on the predicted path."""
        if config.LEAD_SEC > 0 and predicted_path is not None and len(predicted_path) > 1:
            fraction = min(config.LEAD_SEC / config.PRED_SEC, 1.0)
            return np.asarray(predicted_path[int(round(fraction * (len(predicted_path) - 1)))], dtype=float)
        return np.asarray(estimate_xy, dtype=float)

    # ------------------------------------------------------------------ building blocks for the mission
    def go_to(self, tcp_position, aim_world):
        """Move toward a fixed pose. Returns True once the TCP is there (position, aim and joints settled)."""
        self.command_pose(np.asarray(tcp_position, dtype=float), aim_world)
        settled = np.all(np.abs(self.joint_velocity) < np.deg2rad(2.0))
        return (self.position_error < config.GOTO_TOL and self.aim_error_deg < config.GOTO_TOL_DEG
                and settled and self.ik_converged)

    def step_clamp(self, riser_xy, clamp_z):
        """Approach the riser at the clamp point, go in once the aim is right, report when the clamp
        has been held on target long enough. Returns (phase, attached)."""
        engaging = self.aim_error_deg < config.CLAMP_TOL_DEG
        standoff = config.CLAMP_STANDOFF if engaging else config.STANDOFF
        target, aim = self.goal_clamp(riser_xy, clamp_z, standoff)
        self.command_pose(target, aim)
        if engaging:
            on_target = self.position_error < config.CLAMP_TOL and self.aim_error_deg < config.CLAMP_TOL_DEG
            self.seconds_on_target = self.seconds_on_target + self.dt if on_target else 0.0
        else:
            self.seconds_on_target = 0.0
        return ("engage" if engaging else "approach"), self.seconds_on_target >= config.CLAMP_HOLD_SEC

    def record(self, t):
        """Call once per frame when step() is not used (mission mode): keeps the TCP trail."""
        self._record_tcp(t)

    # ------------------------------------------------------------------ per frame
    def step(self, t, estimate_xy, predicted_path, task, mode=config.ARM_MODE):
        """One control step.
        task: SimpleNamespace(tracking_stable, riser_waiting, clamp_z) from run_sim.
        Returns SimpleNamespace(target, aim, tool_err, attached, phase)."""
        out = SimpleNamespace(target=None, aim=None, tool_err=None, attached=False, phase=mode)
        have_riser = estimate_xy is not None and task.tracking_stable

        if mode == "home":
            self.command_joints(self.q_home)

        elif mode == "test":
            q = self.q_home.copy()
            q[0] += np.deg2rad(30) * np.sin(2 * np.pi * t / 6.0)
            self.command_joints(q)

        elif mode == "watch":
            out.target, out.aim = self.goal_watch()

        elif mode == "track":
            if have_riser:
                out.target, out.aim = self.goal_track(self.riser_xy_to_use(estimate_xy, predicted_path))
            else:
                out.target, out.aim = self.goal_standby()
                out.phase = "standby"

        elif mode == "clamp":
            if not have_riser or not task.riser_waiting or task.clamp_z is None:
                out.target, out.aim = self.goal_standby()      # nothing to clamp right now
                out.phase = "standby"
                self.seconds_on_target = 0.0
            else:
                riser_xy = self.riser_xy_to_use(estimate_xy, predicted_path)
                # approach from STANDOFF, go in to CLAMP_STANDOFF once the aim is right
                engaging = self.aim_error_deg < config.CLAMP_TOL_DEG
                standoff = config.CLAMP_STANDOFF if engaging else config.STANDOFF
                out.target, out.aim = self.goal_clamp(riser_xy, task.clamp_z, standoff)
                out.phase = "engage" if engaging else "approach"

        if out.target is not None:
            self.command_pose(out.target, out.aim)
            out.tool_err = self.position_error
            if out.phase == "engage":
                on_target = self.position_error < config.CLAMP_TOL and self.aim_error_deg < config.CLAMP_TOL_DEG
                self.seconds_on_target = self.seconds_on_target + self.dt if on_target else 0.0
                out.attached = self.seconds_on_target >= config.CLAMP_HOLD_SEC

        self.phase = out.phase
        self._record_tcp(t)
        return out

    def _record_tcp(self, t):
        x, y, z = self.tcp_position()
        self.tool_track.append((t, x, y, z))
        self.tool_track = [row for row in self.tool_track if row[0] > t - config.TRAIL_SEC]
