"""Arm control: joint-space modes and a damped-least-squares IK.
Modes (sim_config.ARM_MODE):
  home   hold the home pose
  test   swing joint 1
  track  tool at STANDOFF from the riser, at TOOL_Z, tool axis along TOOL_AIM
  watch  tool held at WATCH_POS with the camera pointing at WATCH_LOOK
Jacobian from PhysX, tool pose from Fabric."""
from types import SimpleNamespace
import numpy as np
from isaacsim.core.prims import Articulation as ArticulationView, XFormPrim
from isaacsim.core.utils.types import ArticulationAction

import sim_config as C
from robots import set_joint_velocity_limits


def quat_to_rot(q):                     # q = [w, x, y, z]
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
                     [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)]])


class ArmController:
    def __init__(self, ctx, world):
        self.arm, self.spec, self.world = ctx.arm, ctx.spec, world
        self.arm_root, self.tool_path, self.stage = ctx.arm_root, ctx.tool_path, ctx.stage
        self.riser_radius = ctx.riser_radius
        self.tool_track = []                                   # (t, x, y, z)
        self.watch_axis = None                                 # set by run_sim from the camera; None = tool_axis
        self.aim_err_deg = 0.0

    # ---------- setup (after world.reset()) ----------
    def initialize(self):
        arm, spec = self.arm, self.spec
        arm.initialize()
        self.ctrl = arm.get_articulation_controller()
        if "kp" in spec.control:
            self.ctrl.set_gains(kps=np.full(arm.num_dof, spec.control["kp"]),
                                kds=np.full(arm.num_dof, spec.control.get("kd", spec.control["kp"] / 10)))
        self.q_home = spec.home
        assert len(self.q_home) == arm.num_dof, f"home_deg has {len(self.q_home)} values, robot has {arm.num_dof} dofs"
        assert self.stage.GetPrimAtPath(self.tool_path).IsValid(), f"tool link not found: {self.tool_path}"
        self.ctrl.apply_action(ArticulationAction(joint_positions=self.q_home))

        props = arm.dof_properties
        self.lo, self.hi = props["lower"], props["upper"]
        print(f"{spec.name}: dofs {arm.dof_names}")
        print(f"  limits [deg]: {np.round(np.degrees(self.lo))} -> {np.round(np.degrees(self.hi))}")

        # physics views for jacobian and tool pose
        self.view = ArticulationView(self.arm_root)
        self.view.initialize()
        if "max_effort" in spec.control:
            self.view.set_max_efforts(np.full((1, arm.num_dof), float(spec.control["max_effort"])))
        self.tool_xf = XFormPrim(self.tool_path)
        self.tool_xf.initialize()
        self.body_names = list(self.view.body_names)
        self.tool_body = self.body_names.index(spec.tool_link)
        self.tool_axis = np.array(spec.task.get("tool_axis", [0, 0, 1]), dtype=float)
        self.reach = float(spec.task.get("reach", 3.0))

        # speed limits
        self.tool_max_vel = float(spec.control.get("max_tool_vel", 1.0))
        self.dt = self.world.get_physics_dt()
        if "max_joint_vel_deg" in spec.control:
            qd = np.deg2rad(np.asarray(spec.control["max_joint_vel_deg"], dtype=float))
            assert len(qd) == arm.num_dof, "max_joint_vel_deg must have one entry per dof"
            set_joint_velocity_limits(self.stage, self.arm_root, arm.dof_names, spec.control["max_joint_vel_deg"])
        else:
            qd = np.full(arm.num_dof, np.deg2rad(90.0))
        self.dq_max = qd * self.dt
        print(f"  tool speed limit {self.tool_max_vel} m/s; joint speed limits {np.round(np.degrees(qd))} deg/s")

        # workspace check (track mode)
        base_xy = np.array(C.ARM_POS[:2], dtype=float)
        d_near = np.linalg.norm(base_xy) - C.R_MAX - (self.riser_radius + C.STANDOFF)
        d_far = np.linalg.norm(base_xy) + C.R_MAX - (self.riser_radius + C.STANDOFF)
        print(f"  target distance from base: {d_near:.2f} .. {d_far:.2f} m (reach {self.reach} m)")
        if d_far > 0.9 * self.reach or d_near < 0.5:
            print("  !! mount/reach mismatch: move ARM_POS, reduce R_MAX, or pick a longer arm")

    # ---------- state ----------
    def tool_pose(self):
        """Tool position (3,) and rotation matrix (3x3), world frame, from physics."""
        pos, quat = self.tool_xf.get_world_poses()
        return np.asarray(pos[0], dtype=float), quat_to_rot(np.asarray(quat[0], dtype=float))

    def tool_pos(self):
        return self.tool_pose()[0]

    def jacobian6(self):
        """6 x num_dof Jacobian of the tool link [linear; angular], world frame."""
        J = np.asarray(self.view.get_jacobians()[0])
        idx = self.tool_body - 1 if J.shape[0] == len(self.body_names) - 1 else self.tool_body
        return J[idx].copy()

    # ---------- task ----------
    def target(self, riser_center_xy):
        """(target position, aim direction): STANDOFF outside the riser on the base side, at TOOL_Z,
        clamped inside the arm's reach."""
        base = np.array(C.ARM_POS, dtype=float)
        d = base[:2] - riser_center_xy
        d /= (np.linalg.norm(d) + 1e-9)
        tgt = np.r_[riser_center_xy + d * (self.riser_radius + C.STANDOFF), C.TOOL_Z]
        v = tgt - base
        dist = np.linalg.norm(v)
        if dist > 0.9 * self.reach:
            tgt = base + v * (0.9 * self.reach / dist)
        return tgt, np.array(C.TOOL_AIM, dtype=float)

    def ik_step(self, q, target, aim_dir, tool_axis=None):
        """One damped-least-squares step: position + tool axis along aim_dir, nullspace pull toward home.
        tool_axis: unit vector in the tool frame to align (default: YAML tool_axis)."""
        p, Rt = self.tool_pose()
        e_p = target - p
        err = float(np.linalg.norm(e_p))
        max_step = self.tool_max_vel * self.dt
        if err > max_step:
            e_p *= max_step / err

        # orientation error as a rotation vector with true magnitude (works from 0 to 180 deg)
        a_cur = Rt @ (self.tool_axis if tool_axis is None else tool_axis)
        a_des = aim_dir / (np.linalg.norm(aim_dir) + 1e-9)
        c = np.cross(a_cur, a_des)
        s, d = np.linalg.norm(c), float(a_cur @ a_des)
        ang = np.arctan2(s, d)
        if s < 1e-6:                                            # parallel or anti-parallel
            c = np.cross(a_cur, [0.0, 0.0, 1.0])
            if np.linalg.norm(c) < 1e-6:
                c = np.array([1.0, 0.0, 0.0])
            s = np.linalg.norm(c)
        e_r = c / s * ang
        self.aim_err_deg = float(np.degrees(ang))

        e = np.r_[e_p, C.IK_W_ROT * e_r]
        J = self.jacobian6()
        J[3:] *= C.IK_W_ROT
        JJt = J @ J.T + C.IK_LAMBDA ** 2 * np.eye(6)
        dq = J.T @ np.linalg.solve(JJt, e)
        N = np.eye(len(q)) - J.T @ np.linalg.solve(JJt, J)
        dq += N @ (C.IK_K_POSTURE * (self.q_home - q))
        ratio = np.max(np.abs(dq) / self.dq_max)               # per-joint speed limit, direction preserved
        if ratio > 1.0:
            dq /= ratio
        return np.clip(q + dq, self.lo, self.hi), err

    # ---------- per-frame ----------
    def step(self, t, est, pred_pts, mode=C.ARM_MODE):
        """Runs one control step. Returns SimpleNamespace(target, aim, tool_err) (fields None if idle)."""
        out = SimpleNamespace(target=None, aim=None, tool_err=None)

        if mode == "test":
            q = self.q_home.copy()
            q[0] = np.deg2rad(30) * np.sin(2 * np.pi * t / 6.0)
            self.ctrl.apply_action(ArticulationAction(joint_positions=q))

        elif mode == "track" and est is not None:
            goal_xy = est
            if C.LEAD_SEC > 0 and pred_pts is not None and len(pred_pts) > 1:
                frac = min(C.LEAD_SEC / C.PRED_SEC, 1.0)
                goal_xy = pred_pts[int(round(frac * (len(pred_pts) - 1)))]
            out.target, out.aim = self.target(np.asarray(goal_xy, dtype=float))
            q_now = np.asarray(self.arm.get_joint_positions(), dtype=float)
            q_cmd, out.tool_err = self.ik_step(q_now, out.target, out.aim)
            self.ctrl.apply_action(ArticulationAction(joint_positions=q_cmd))

        elif mode == "watch":
            pos = np.asarray(C.WATCH_POS, dtype=float)
            aim = np.asarray(C.WATCH_LOOK, dtype=float) - pos
            aim /= np.linalg.norm(aim)
            out.target, out.aim = pos, aim
            q_now = np.asarray(self.arm.get_joint_positions(), dtype=float)
            q_cmd, out.tool_err = self.ik_step(q_now, pos, aim, tool_axis=self.watch_axis)
            self.ctrl.apply_action(ArticulationAction(joint_positions=q_cmd))

        # mode == "home": the home action from initialize() stays active

        tp = self.tool_pos()
        self.tool_track.append((t, tp[0], tp[1], tp[2]))
        self.tool_track = [r for r in self.tool_track if r[0] > t - C.TRAIL_SEC]
        return out
