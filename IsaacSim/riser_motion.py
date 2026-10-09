"""The 'nature': how the riser moves relative to the rig. Sum of random sinusoids, bounded by R_MAX."""
import numpy as np
from pxr import UsdGeom, Gf

import sim_config as C


class RiserMotion:
    def __init__(self, stage, prim_path="/World/Riser"):
        self.xform = UsdGeom.XformCommonAPI(stage.GetPrimAtPath(prim_path))
        rng = np.random.default_rng(C.SEED)
        self.wx, self.px, self.ax = self._make_axis(rng)
        self.wy, self.py, self.ay = self._make_axis(rng)
        print("riser motion periods x", np.round(2 * np.pi / self.wx, 1),
              " y", np.round(2 * np.pi / self.wy, 1))

    @staticmethod
    def _make_axis(rng):
        periods = rng.uniform(C.T_MIN, C.T_MAX, C.N_COMP)
        phases = rng.uniform(0, 2 * np.pi, C.N_COMP)
        amps = rng.uniform(0.3, 1.0, C.N_COMP)
        amps *= (C.R_MAX / np.sqrt(2)) / amps.sum()        # |offset| <= R_MAX always
        return 2 * np.pi / periods, phases, amps

    def offset(self, t):
        """(dx, dy) of the riser from well center at time t."""
        return np.array([np.sum(self.ax * np.sin(self.wx * t + self.px)),
                         np.sum(self.ay * np.sin(self.wy * t + self.py))])

    def update(self, t):
        """Moves the riser prim to its pose at time t. Returns the ground-truth offset (2,)."""
        d = self.offset(t)
        self.xform.SetTranslate(Gf.Vec3d(float(d[0]), float(d[1]), 0.0))
        return d
