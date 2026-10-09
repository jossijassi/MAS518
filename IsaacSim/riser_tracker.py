"""Riser tracking from 2D lidar hits: background subtraction, cluster segmentation,
circle fit with known radius, constant-acceleration Kalman filter, prediction.
Pure numpy - no Isaac Sim dependencies, so it can be reused in a ROS 2 node."""
import numpy as np


def fit_circle_known_r(P, r, c0, iters=5):
    """Gauss-Newton least-squares circle center with known radius.
    P: Nx2 points, r: radius, c0: initial center guess. Returns 2-vector."""
    c = np.asarray(c0, dtype=float).copy()
    for _ in range(iters):
        d = P - c
        rho = np.linalg.norm(d, axis=1)
        rho[rho < 1e-6] = 1e-6
        J = -d / rho[:, None]                    # d(residual)/dc
        res = rho - r
        step, *_ = np.linalg.lstsq(J, -res, rcond=None)
        c = c + step
        if np.linalg.norm(step) < 1e-5:
            break
    return c


class CAKalman2D:
    """Constant-acceleration Kalman filter for a 2D point. State: [x, y, vx, vy, ax, ay]."""

    def __init__(self, sigma_jerk=0.5, sigma_meas=0.02):
        self.x = None
        self.P = None
        self.t = None
        self.q = sigma_jerk ** 2                 # process noise (jerk) [m/s^3]^2
        self.r0 = sigma_meas ** 2                # default measurement noise [m^2]

    def _FQ(self, dt):
        I = np.eye(2); Z = np.zeros((2, 2))
        F = np.block([[I, dt * I, 0.5 * dt**2 * I],
                      [Z, I, dt * I],
                      [Z, Z, I]])
        g = np.array([dt**3 / 6, dt**2 / 2, dt])
        G = np.kron(g[:, None], I)               # 6x2
        return F, self.q * G @ G.T

    def state_at(self, t):
        """Predicted state at time t (no update)."""
        if self.x is None:
            return None
        F, _ = self._FQ(max(t - self.t, 0.0))
        return F @ self.x

    def step(self, t, z, r=None):
        """Advance to t and fuse measurement z (2,). r: measurement variance [m^2]."""
        z = np.asarray(z, dtype=float)
        if self.x is None:
            self.x = np.r_[z, 0, 0, 0, 0]
            self.P = np.diag([0.05**2, 0.05**2, 1.0, 1.0, 1.0, 1.0])
            self.t = t
            return self.x[:2].copy()
        F, Q = self._FQ(max(t - self.t, 1e-3))
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        H = np.zeros((2, 6)); H[0, 0] = H[1, 1] = 1.0
        R = np.eye(2) * (self.r0 if r is None else r)
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ (z - H @ self.x)
        self.P = (np.eye(6) - K @ H) @ self.P
        self.t = t
        return self.x[:2].copy()


class StaticMask:
    """Occupancy-grid background filter: cells hit in nearly every recent scan are static."""

    def __init__(self, cell=0.05, n_scans=30, static_frac=0.8, extent=6.0):
        self.cell = cell
        self.n = n_scans                         # scans kept (30 at 10 Hz = 3 s)
        self.frac = static_frac
        self.half = int(extent / cell)           # grid covers +/- extent metres
        size = 2 * self.half + 1
        self.hits = np.zeros((n_scans, size, size), dtype=bool)
        self.k = 0
        self.filled = 0

    def _idx(self, P):
        ij = np.floor(P / self.cell).astype(int) + self.half
        ok = np.all((ij >= 0) & (ij < 2 * self.half + 1), axis=1)
        return ij, ok

    def update(self, P):
        """Register one scan of world-frame points (Nx2)."""
        ij, ok = self._idx(P)
        frame = np.zeros_like(self.hits[0])
        frame[ij[ok, 0], ij[ok, 1]] = True
        self.hits[self.k % self.n] = frame
        self.k += 1
        self.filled = min(self.filled + 1, self.n)

    def filter(self, P):
        """Return only points that are NOT in static cells. Passes everything until warmed up."""
        if self.filled < self.n // 2:
            return P
        occ = self.hits[:self.filled].mean(axis=0)       # fraction of scans each cell was hit
        ij, ok = self._idx(P)
        static = np.zeros(len(P), dtype=bool)
        static[ok] = occ[ij[ok, 0], ij[ok, 1]] >= self.frac
        return P[~static]


class RiserTracker:
    """Finds the riser (cylinder of known radius) in 2D lidar hits, tracks it, predicts ahead."""

    def __init__(self, radius, init_xy=(0.0, 0.0), gate_r=1.0,
                 trail_sec=5.0, pred_sec=1.0, min_pts=8,
                 jump=0.15, max_rms=0.03, sigma_jerk=0.5):
        self.radius = float(radius)
        self.est = np.asarray(init_xy, dtype=float)
        self.gate_r = gate_r
        self.trail_sec = trail_sec
        self.pred_sec = pred_sec
        self.min_pts = min_pts
        self.jump = jump                         # gap [m] between neighbours that splits a cluster
        self.max_rms = max_rms                   # reject fits worse than this [m]
        self.kf = CAKalman2D(sigma_jerk=sigma_jerk)
        self.bg = StaticMask()
        self.track = []                          # list of (t, x, y)
        self.locked = False
        self.last_rms = None
        self.stats = {}
        self.last_update_t = None
        self.stale_sec = 1.0

    # ---------- segmentation ----------
    def _clusters(self, P, sensor_xy):
        """Split points into clusters of angularly adjacent points without large gaps."""
        if len(P) < self.min_pts:
            return []
        ang = np.arctan2(P[:, 1] - sensor_xy[1], P[:, 0] - sensor_xy[0])
        P = P[np.argsort(ang)]
        gaps = np.linalg.norm(np.diff(P, axis=0), axis=1)
        cuts = np.flatnonzero(gaps > self.jump) + 1
        return [c for c in np.split(P, cuts) if len(c) >= self.min_pts]

    # ---------- candidate scoring ----------
    def _score(self, C, sensor_xy):
        """Fit a circle of known radius to cluster C. Returns (center, rms) or None."""
        chord = np.linalg.norm(C[-1] - C[0])
        if chord > 2.2 * self.radius:                    # too wide to be the riser
            self.stats["rej_chord"] = self.stats.get("rej_chord", 0) + 1
            return None
        c0 = C.mean(axis=0)                              # seed: centroid pushed away from sensor
        away = c0 - sensor_xy
        c0 = c0 + away / (np.linalg.norm(away) + 1e-9) * self.radius * 0.7
        c = fit_circle_known_r(C, self.radius, c0)
        rms = float(np.sqrt(np.mean((np.linalg.norm(C - c, axis=1) - self.radius) ** 2)))
        if rms > self.max_rms:
            self.stats["rej_rms"] = self.stats.get("rej_rms", 0) + 1
            self.stats["best_rms"] = round(min(self.stats.get("best_rms", 9.0), rms), 4)
            return None
        # convexity: the center must be farther from the sensor than the points
        if np.linalg.norm(c - sensor_xy) <= np.linalg.norm(C - sensor_xy, axis=1).mean():
            self.stats["rej_concave"] = self.stats.get("rej_concave", 0) + 1
            return None
        return c, rms

        # ---------- estimation ----------
    def update(self, t, P_xy, sensor_xy):
        """P_xy: Nx2 world-frame hits from ONE scan. sensor_xy: lidar position (2,).
        Returns the filtered estimate (2,) or None if no valid candidate."""
        P = np.asarray(P_xy, dtype=float)
        sensor_xy = np.asarray(sensor_xy, dtype=float)

        # background subtraction
        self.bg.update(P)
        P = self.bg.filter(P)
        if self.bg.filled < self.bg.n:                   # don't lock until background is learned
            self._trim(t)
            self.stats = {"warming_up": f"{self.bg.filled}/{self.bg.n}"}
            return None

        clusters = self._clusters(P, sensor_xy)
        self.stats = {"pts_in": len(P_xy), "pts_moving": len(P), "clusters": len(clusters),
                      "chords": [round(float(np.linalg.norm(C[-1] - C[0])), 3) for C in clusters]}

        # lost the track? re-acquire with a wide gate instead of propagating a stale state
        if self.locked and self.last_update_t is not None and t - self.last_update_t > self.stale_sec:
            self.locked = False
            self.kf.x = None
            self.stats["relock"] = True

        # candidate selection
        gate_center = self.kf.state_at(t)[:2] if self.locked else self.est
        best, best_cost = None, np.inf
        for C in clusters:
            r = self._score(C, sensor_xy)
            if r is None:
                continue
            c, rms = r
            cost = rms
            if self.locked:                              # prefer continuity once locked
                d = np.linalg.norm(c - gate_center)
                if d > self.gate_r:
                    self.stats["rej_gate"] = self.stats.get("rej_gate", 0) + 1
                    continue
                cost += 0.02 * d
            if cost < best_cost:
                best, best_cost, self.last_rms = c, cost, rms

        self._trim(t)
        if best is None:
            return None

        # fuse into the Kalman filter, weighted by fit quality
        self.est = self.kf.step(t, best, r=max(self.last_rms, 0.005) ** 2)
        self.locked = True
        self.last_update_t = t
        self.track.append((t, self.est[0], self.est[1]))
        return self.est.copy()

    def _trim(self, t):
        self.track = [r for r in self.track if r[0] > t - self.trail_sec]

    # ---------- history / prediction ----------
    def trail(self):
        """Kx3 array of (t, x, y) over the last trail_sec, oldest first."""
        return np.array(self.track) if self.track else np.zeros((0, 3))

    def predict(self, t_now, n=20):
        """nx2 array of predicted (x, y) from now to now + pred_sec, or None if no fresh track."""
        if self.kf.x is None:
            return None
        if self.last_update_t is not None and t_now - self.last_update_t > self.stale_sec:
            return None
        return np.array([self.kf.state_at(t_now + dt)[:2]
                         for dt in np.linspace(0, self.pred_sec, n)])

    def velocity(self):
        """Current velocity estimate (m/s) or None."""
        return None if self.kf.x is None else self.kf.x[2:4].copy()