"""Offline check of the lidar -> center estimate chain, without Isaac Sim or ROS 2.
A 2D lidar is ray-cast against a moving circle (the riser) and static clutter; each scan goes
through the same steps as ros2/riser_estimator_node.py: PointCloud2 bytes in the lidar frame,
unpack, transform with a quaternion, RiserTracker. Run:  python3 tests/test_offline_pipeline.py"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import pointcloud as pc                     # noqa: E402
from riser_tracker import RiserTracker     # noqa: E402

RADIUS = 1.5494 / 2.0
LIDAR_POS = np.array([2.15, 2.85, 0.125])
LIDAR_YAW = np.radians(-135.0)
FOV = np.radians(110.0)
N_BEAMS, SCAN_HZ, NOISE = 720, 10.0, 0.005


def riser_offset(t, rng_seed=42, r_max=1.0, n=3, t_min=6.0, t_max=15.0):
    """Same model as riser_motion.RiserMotion.offset."""
    rng = np.random.default_rng(rng_seed)
    out = []
    for _ in range(2):
        w = 2 * np.pi / rng.uniform(t_min, t_max, n)
        ph = rng.uniform(0, 2 * np.pi, n)
        a = rng.uniform(0.3, 1.0, n)
        a *= (r_max / np.sqrt(2)) / a.sum()
        out.append(np.sum(a * np.sin(w * t + ph)))
    return np.array(out)


def ray_circle(o, d, c, r):
    """Distance along unit rays d (Nx2) from o to circle (c, r); inf where missed."""
    oc = o - c
    b = d @ oc
    disc = b ** 2 - (oc @ oc - r ** 2)
    s = -b - np.sqrt(np.maximum(disc, 0))
    return np.where((disc > 0) & (s > 0), s, np.inf)


def ray_segment(o, d, a, b):
    e = b - a
    den = d[:, 0] * (-e[1]) - d[:, 1] * (-e[0])
    rhs = a - o
    with np.errstate(divide="ignore", invalid="ignore"):
        s = (rhs[0] * (-e[1]) - rhs[1] * (-e[0])) / den
        u = (d[:, 0] * rhs[1] - d[:, 1] * rhs[0]) / den
    return np.where((np.abs(den) > 1e-9) & (s > 0) & (u >= 0) & (u <= 1), s, np.inf)


# static clutter in world: a wall behind the riser and a post (things the background mask must learn)
WALLS = [(np.array([-3.0, -2.5]), np.array([2.0, -3.5])), (np.array([-3.5, -2.0]), np.array([-3.0, 2.5]))]
POST = (np.array([-1.8, 1.6]), 0.15)


def simulate_scan(t, rng):
    """Returns Nx3 hits in the lidar frame."""
    az = np.linspace(-FOV / 2, FOV / 2, int(N_BEAMS * FOV / (2 * np.pi)))
    d_world = np.c_[np.cos(az + LIDAR_YAW), np.sin(az + LIDAR_YAW)]
    o = LIDAR_POS[:2]
    rng_hit = ray_circle(o, d_world, riser_offset(t), RADIUS)
    rng_hit = np.minimum(rng_hit, ray_circle(o, d_world, *POST))
    for a, b in WALLS:
        rng_hit = np.minimum(rng_hit, ray_segment(o, d_world, a, b))
    ok = np.isfinite(rng_hit) & (rng_hit < 30.0)
    r = rng_hit[ok] + rng.normal(0, NOISE, ok.sum())
    return np.c_[r * np.cos(az[ok]), r * np.sin(az[ok]), np.zeros(ok.sum())]


def main(duration=60.0):
    rng = np.random.default_rng(0)
    # tf well_center <- lidar as the sim publishes it (quaternion round trip on purpose)
    Rz = np.array([[np.cos(LIDAR_YAW), -np.sin(LIDAR_YAW), 0],
                   [np.sin(LIDAR_YAW), np.cos(LIDAR_YAW), 0], [0, 0, 1]])
    q = pc.matrix_to_quat(Rz)
    R = pc.quat_to_matrix(*q)
    assert np.allclose(R, Rz), "quaternion round trip failed"

    trk = RiserTracker(RADIUS)
    errs, n_est, n_scans = [], 0, 0
    for k in range(int(duration * SCAN_HZ)):
        t = k / SCAN_HZ
        P_lidar = simulate_scan(t, rng)
        data, step = pc.pack_xyz(P_lidar)                              # -> PointCloud2.data
        P_back = pc.unpack_xyz(data, step, [0, 4, 8], len(P_lidar))    # <- in the node
        assert np.allclose(P_back, P_lidar, atol=1e-5)
        P = pc.transform_points(P_back, R, LIDAR_POS)
        est = trk.update(t, P[:, :2], LIDAR_POS[:2])
        n_scans += 1
        if est is not None:
            n_est += 1
            if t > 5.0:
                errs.append(np.linalg.norm(est - riser_offset(t)))

    errs = np.array(errs)
    print(f"scans {n_scans}, estimates {n_est}, after warm-up: mean err {errs.mean()*100:.2f} cm, "
          f"p95 {np.percentile(errs, 95)*100:.2f} cm, max {errs.max()*100:.2f} cm")
    assert len(errs) > 0.8 * (duration - 5.0) * SCAN_HZ, "tracker lost the riser too often"
    assert np.percentile(errs, 95) < 0.03, "tracking error too large"
    print("OK")


if __name__ == "__main__":
    main()
