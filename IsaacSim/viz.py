"""Everything drawn with debug_draw: lidar beams, ghost riser, tracking trail, prediction,
tool trail / future, and the point markers. Pure visualization - no state the simulation depends on."""
import numpy as np
from isaacsim.util.debug_draw import _debug_draw

import sim_config as C


def dist_color(d):
    t = float(np.clip((d - C.NEAR) / (C.FAR - C.NEAR), 0.0, 1.0))
    return (1.0 - t, t, 0.0, 1.0)


class Drawer:
    def __init__(self, riser_radius):
        self.draw = _debug_draw.acquire_debug_draw_interface()
        self.riser_radius = riser_radius
        self.z_track = C.LIDAR_POS[2]
        self.az = np.linspace(-np.pi, np.pi, C.N_BEAMS, endpoint=False)
        self.dirs_local = np.stack([np.cos(self.az), np.sin(self.az), np.zeros_like(self.az)], axis=1)
        self.bin_w = 2 * np.pi / C.N_BEAMS
        self.fov_mask = np.abs(np.degrees(self.az)) <= C.FOV_DEG / 2
        self.history = 1 if C.LIDAR_ROTATING_VIEW else int(np.ceil(C.FPS_GUESS / C.SCAN_HZ)) + 1
        self.hist = np.full((self.history, C.N_BEAMS), np.inf)
        self.frame = 0

    # ---------- beams ----------
    def _beams(self, t, scan, dt):
        pts, dist = scan.pts, scan.dist
        hit_az = np.arctan2(pts[:, 1], pts[:, 0])
        bins = ((hit_az + np.pi) // self.bin_w).astype(int) % C.N_BEAMS
        cur = np.full(C.N_BEAMS, np.inf)
        np.minimum.at(cur, bins, dist)
        self.hist[self.frame % self.history] = cur
        beam_dist = self.hist.min(axis=0)
        has_hit = np.isfinite(beam_dist)

        if C.LIDAR_ROTATING_VIEW:
            sweep = 2 * np.pi * C.SCAN_HZ * dt
            a_end = (2 * np.pi * C.SCAN_HZ * t) % (2 * np.pi)
            in_sector = ((self.az - (a_end - sweep)) % (2 * np.pi)) <= sweep
            show = (in_sector | has_hit) & self.fov_mask
        else:
            show = self.fov_mask

        length = np.where(has_hit, beam_dist, C.MAX_RANGE)
        ends = scan.origin + (self.dirs_local @ scan.R) * length[:, None]
        idx = np.flatnonzero(show)
        if len(idx):
            colors = [dist_color(beam_dist[i]) if has_hit[i] else C.WHITE for i in idx]
            widths = [3.0 if has_hit[i] else 1.0 for i in idx]
            self.draw.draw_lines([tuple(scan.origin)] * len(idx), ends[idx].tolist(), colors, widths)

    # ---------- ghost riser (from ground truth) ----------
    def _ghost(self, truth_xy):
        cx, cy, r = float(truth_xy[0]), float(truth_xy[1]), self.riser_radius
        n = 180
        ang = np.linspace(0, 2 * np.pi, n, endpoint=False)
        ring = [(cx + r * np.cos(a), cy + r * np.sin(a), self.z_track) for a in ang]
        self.draw.draw_lines(ring, ring[1:] + ring[:1], [(0.9, 0.3, 0.3, 0.6)] * n, [2.0] * n)
        top = C.RISER_Z0 + C.RISER_PART_H * C.N_RISER_PARTS
        for a in ang[::15]:
            x, y = cx + r * np.cos(a), cy + r * np.sin(a)
            self.draw.draw_lines([(x, y, C.RISER_Z0)], [(x, y, top)], [(0.9, 0.3, 0.3, 0.3)], [1.0])

    # ---------- trails ----------
    def _trail(self, T, t, color, z=None):
        """T: Kx3 (t,x,y) or Kx4 (t,x,y,z). Fades with age."""
        if len(T) < 2:
            return
        age = (t - T[:, 0]) / C.TRAIL_SEC
        P = T[:, 1:] if T.shape[1] == 4 else np.c_[T[:, 1:3], np.full(len(T), z)]
        p0 = [tuple(p) for p in P[:-1]]
        p1 = [tuple(p) for p in P[1:]]
        col = [(*color, float(1.0 - a)) for a in age[1:]]
        self.draw.draw_lines(p0, p1, col, [4.0] * len(p0))

    # ---------- one frame ----------
    def frame_update(self, t, dt, scan, tracker, truth_xy, est, pred_pts, arm, arm_out):
        self.frame += 1
        self.draw.clear_lines()
        self.draw.clear_points()

        self._beams(t, scan, dt)
        if C.TRANSLUCENT:
            self._ghost(truth_xy)

        # riser estimate trail (blue) and prediction (yellow)
        self._trail(tracker.trail(), t, (0.2, 0.6, 1.0), z=self.z_track)
        if pred_pts is not None:
            p0 = [(x, y, self.z_track) for x, y in pred_pts[:-1]]
            p1 = [(x, y, self.z_track) for x, y in pred_pts[1:]]
            self.draw.draw_lines(p0, p1, [(1.0, 0.9, 0.1, 1.0)] * len(p0), [4.0] * len(p0))

        # tool trail (green), tool future path (orange), current pull tool -> target
        self._trail(np.array(arm.tool_track) if arm.tool_track else np.zeros((0, 4)), t, (0.2, 1.0, 0.4))
        if C.ARM_MODE == "track" and pred_pts is not None:
            path = [tuple(arm.target(np.asarray(p, dtype=float))[0]) for p in pred_pts]
            self.draw.draw_lines(path[:-1], path[1:], [(1.0, 0.5, 0.0, 0.8)] * (len(path) - 1),
                                 [3.0] * (len(path) - 1))
            if arm_out.target is not None:
                self.draw.draw_lines([tuple(arm.tool_pos())], [tuple(float(v) for v in arm_out.target)],
                                     [(1.0, 0.5, 0.0, 0.5)], [2.0])

        # markers: estimate (big blue), ground truth (small white), tool target (orange)
        pts, cols, sizes = [], [], []
        if est is not None:
            pts += [(float(est[0]), float(est[1]), self.z_track),
                    (float(truth_xy[0]), float(truth_xy[1]), self.z_track)]
            cols += [(0.2, 0.6, 1.0, 1.0), (1.0, 1.0, 1.0, 1.0)]
            sizes += [14.0, 8.0]
        if arm_out.target is not None:
            pts.append(tuple(float(v) for v in arm_out.target))
            cols.append((1.0, 0.5, 0.0, 1.0))
            sizes.append(12.0)
        if pts:
            self.draw.draw_points(pts, cols, sizes)
