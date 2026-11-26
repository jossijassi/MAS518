"""The 'nature': how the riser moves relative to the rig.
  xy:  sum of random sinusoids, bounded by R_MAX (platform / current offset)
  z:   lowering sequence  (go to clamp point -> wait for clamp -> next point ...)
       + heave: sum of random sinusoids, bounded by HEAVE_AMP
Parts are added on top of the stack as the riser goes down (N_RISER_START .. N_RISER_MAX).
Ground truth only: nothing here is visible to the tracker or the arm except through the sensors."""
import numpy as np
from pxr import UsdGeom, Gf

import sim_config as C


class RiserMotion:
    LOWER, WAIT, DONE = "lower", "wait", "done"

    def __init__(self, stage, add_part_fn=None, n_parts=None):
        self.xform = UsdGeom.XformCommonAPI(stage.GetPrimAtPath("/World/Riser"))
        self.xform_xy = UsdGeom.XformCommonAPI(stage.GetPrimAtPath("/World/RiserXY"))
        self.add_part_fn = add_part_fn
        self.n_parts = n_parts if n_parts is not None else C.N_RISER_START

        rng = np.random.default_rng(C.SEED)
        self.wx, self.px, self.ax = self._make_axis(rng, C.T_MIN, C.T_MAX, C.R_MAX / np.sqrt(2))
        self.wy, self.py, self.ay = self._make_axis(rng, C.T_MIN, C.T_MAX, C.R_MAX / np.sqrt(2))
        self.wz, self.pz, self.az = self._make_axis(rng, C.HEAVE_T_MIN, C.HEAVE_T_MAX, C.HEAVE_AMP)
        print("riser motion periods x", np.round(2 * np.pi / self.wx, 1),
              " y", np.round(2 * np.pi / self.wy, 1), " heave", np.round(2 * np.pi / self.wz, 1))

        # lowering state
        self.z_clamp = C.ARM_POS[2] + C.CLAMP_POINT_ABOVE_BASE      # world z where a clamp point must stop
        self.z_lower = 0.0                                    # riser frame offset (without heave)
        self.v = 0.0
        self.state = self.WAIT
        self.t_state = 0.0
        self.t_last = None
        self._clamp_flag = False
        self.idx = self._first_index()
        self._check_add_parts()

    # ---------- sinusoids ----------
    @staticmethod
    def _make_axis(rng, t_min, t_max, amp_max):
        periods = rng.uniform(t_min, t_max, C.N_COMP)
        phases = rng.uniform(0, 2 * np.pi, C.N_COMP)
        amps = rng.uniform(0.3, 1.0, C.N_COMP)
        amps *= amp_max / amps.sum()                          # |sum| <= amp_max always
        return 2 * np.pi / periods, phases, amps

    def offset(self, t):
        """(dx, dy) of the riser from well center at time t."""
        return np.array([np.sum(self.ax * np.sin(self.wx * t + self.px)),
                         np.sum(self.ay * np.sin(self.wy * t + self.py))])

    def heave(self, t):
        return float(np.sum(self.az * np.sin(self.wz * t + self.pz)))

    # ---------- clamp points ----------
    def clamp_points(self):
        """z of every clamp point in the riser frame, bottom to top: CLAMP_INSET from each end of each part."""
        pts = []
        for k in range(self.n_parts):
            z_bot = C.RISER_Z0 + C.RISER_PART_H * k
            pts.append((k, "bottom", z_bot + C.CLAMP_POINT_INSET))
            pts.append((k, "top", z_bot + C.RISER_PART_H - C.CLAMP_POINT_INSET))
        return pts

    def _first_index(self):
        """First clamp point that is at or above the stop height at start."""
        for i, (_, _, zc) in enumerate(self.clamp_points()):
            if zc + self.z_lower >= self.z_clamp - 1e-6:
                return i
        return 0

    @property
    def active(self):
        """(part index, 'bottom'|'top', z in riser frame) of the clamp point being served, or None."""
        pts = self.clamp_points()
        return pts[self.idx] if self.idx < len(pts) else None

    def clamp_world_z(self, t):
        """World z of the active clamp point right now (includes heave)."""
        a = self.active
        return None if a is None else a[2] + self.z_lower + self.heave(t)

    def clamp_done(self):
        """Call when the arm has attached the clamp (used when WAIT_FOR_ARM is True)."""
        self._clamp_flag = True

    def _check_add_parts(self):
        """Keep N_RISER_AHEAD parts above the part being clamped, up to N_RISER_MAX."""
        a = self.active
        if a is None or self.add_part_fn is None:
            return
        while self.n_parts < C.N_RISER_MAX and self.n_parts < a[0] + 1 + C.N_RISER_AHEAD:
            self.add_part_fn(self.n_parts)
            self.n_parts += 1
            print(f"  riser: added part {self.n_parts - 1} (now {self.n_parts})")

    # ---------- lowering state machine ----------
    def _step_lowering(self, t):
        dt = 0.0 if self.t_last is None else t - self.t_last
        self.t_last = t
        a = self.active
        if a is None:
            self.state = self.DONE
            return

        if self.state == self.WAIT:
            waited = t - self.t_state
            go = self._clamp_flag if C.WAIT_FOR_ARM else waited >= C.CLAMP_WAIT_SEC
            if go and waited >= 0.5:                                 # small minimum dwell
                self._clamp_flag = False
                self.idx += 1
                self._check_add_parts()
                if self.active is None:
                    self.state = self.DONE
                    print("  riser: all clamp points served")
                else:
                    self.state = self.LOWER
                    self.t_state = t
                    k, side, _ = self.active
                    print(f"  riser: lowering to clamp point part {k} {side}")
            return

        if self.state == self.LOWER:
            z_goal = self.z_clamp - a[2]                      # z_lower that puts the clamp point at z_clamp
            d = z_goal - self.z_lower                         # < 0: going down
            v_goal = -min(C.LOWER_SPEED, np.sqrt(2 * C.LOWER_ACCEL * abs(d)))
            dv = np.clip(v_goal - self.v, -C.LOWER_ACCEL * dt, C.LOWER_ACCEL * dt)
            self.v += dv
            self.z_lower += self.v * dt
            if abs(d) < 0.002:
                self.z_lower, self.v = z_goal, 0.0
                self.state = self.WAIT
                self.t_state = t
                k, side, _ = a
                print(f"  riser: at clamp point part {k} {side} (t={t:.1f}s) - waiting for clamp")

    # ---------- per frame ----------
    def update(self, t):
        """Moves the riser prims to their pose at time t. Returns the ground-truth xy offset (2,)."""
        self._step_lowering(t)
        d = self.offset(t)
        self.z = self.z_lower + self.heave(t)
        self.xform.SetTranslate(Gf.Vec3d(float(d[0]), float(d[1]), float(self.z)))
        self.xform_xy.SetTranslate(Gf.Vec3d(float(d[0]), float(d[1]), 0.0))
        return d
