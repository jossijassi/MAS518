"""Pure-numpy helpers shared by the Isaac Sim ROS 2 publisher and the ROS 2 estimator node:
PointCloud2 byte packing/unpacking, LaserScan -> points, quaternions and rigid transforms.
No ROS or Isaac Sim imports, so everything here can be unit tested with plain python."""
import numpy as np

FLOAT32 = 7                                      # sensor_msgs/PointField.FLOAT32


# ---------------- PointCloud2 ----------------
def xyz_fields():
    """(name, offset, datatype, count) for an x, y, z float32 cloud, point_step 12."""
    return [("x", 0, FLOAT32, 1), ("y", 4, FLOAT32, 1), ("z", 8, FLOAT32, 1)]


def pack_xyz(P):
    """Nx3 points -> (bytes, point_step) for PointCloud2.data, little endian float32."""
    P = np.ascontiguousarray(np.asarray(P, dtype="<f4").reshape(-1, 3))
    return P.tobytes(), 12


def unpack_xyz(data, point_step, offsets, n_points, big_endian=False):
    """PointCloud2.data -> Nx3 float64, NaN/inf rows dropped.
    offsets: byte offsets of x, y, z (all FLOAT32). Works for clouds with extra fields
    (intensity, ring, ...) because only the x/y/z columns are read."""
    buf = np.frombuffer(bytes(data), dtype=np.uint8)
    n = min(n_points, len(buf) // point_step)
    rows = buf[:n * point_step].reshape(n, point_step)
    dt = np.dtype(">f4" if big_endian else "<f4")
    P = np.stack([rows[:, o:o + 4].copy().view(dt)[:, 0] for o in offsets], axis=1).astype(float)
    return P[np.all(np.isfinite(P), axis=1)]


# ---------------- LaserScan ----------------
def scan_to_xy(ranges, angle_min, angle_increment, range_min=0.0, range_max=np.inf):
    """LaserScan ranges -> Nx3 points in the scan frame (z = 0), invalid ranges dropped."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r > max(range_min, 0.01)) & (r < range_max)
    return np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), np.zeros(ok.sum())]


# ---------------- rotations / transforms ----------------
def quat_to_matrix(x, y, z, w):
    """ROS quaternion order (x, y, z, w) -> 3x3 rotation matrix."""
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
                     [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)]])


def matrix_to_quat(R):
    """3x3 rotation matrix -> ROS quaternion (x, y, z, w)."""
    R = np.asarray(R, dtype=float)
    tr = np.trace(R)
    if tr > 0:
        s = 2.0 * np.sqrt(tr + 1.0)
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * np.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
        q = np.zeros(3)
        q[i] = 0.25 * s
        q[j] = (R[j, i] + R[i, j]) / s
        q[k] = (R[k, i] + R[i, k]) / s
        x, y, z = q
        w = (R[k, j] - R[j, k]) / s
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


def transform_points(P, R, t):
    """Apply p' = R p + t to Nx3 points."""
    return np.asarray(P, dtype=float) @ np.asarray(R, dtype=float).T + np.asarray(t, dtype=float)
