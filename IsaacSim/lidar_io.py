"""Reads the RTX lidar each frame: point cloud in the lidar frame, sensor pose, FOV filtering,
world-frame hits. Knows nothing about tracking or drawing."""
from types import SimpleNamespace
import numpy as np
import omni.replicator.core as rep

import sim_config as C


class LidarReader:
    def __init__(self, lidar):
        rp = rep.create.render_product(lidar.paths[0], resolution=(1, 1))
        self.annot = rep.AnnotatorRegistry.get_annotator("IsaacExtractRTXSensorPointCloud")
        self.annot.attach([rp.path])
        self.last_sig = None

    def read(self):
        """Returns a Scan, or None if the sensor has not produced data yet.
        scan.new is True only when the sensor delivered a different scan than last frame."""
        out = self.annot.get_data()
        if not out or len(out.get("data", [])) == 0:
            return None

        pts = np.asarray(out["data"], dtype=np.float32).reshape(-1, 3)
        xf = np.asarray(out["info"]["transform"], dtype=np.float64).reshape(4, 4)   # row-major, sensor -> world
        dist = np.linalg.norm(pts, axis=1)
        keep = dist > 0.01
        pts, dist = pts[keep], dist[keep]

        # simulated field of view: drop hits outside +/- FOV_DEG/2 in the lidar frame
        az_deg = np.degrees(np.arctan2(pts[:, 1], pts[:, 0]))
        in_fov = np.abs(az_deg) <= C.FOV_DEG / 2
        pts, dist = pts[in_fov], dist[in_fov]

        hits_world = (np.c_[pts, np.ones(len(pts))] @ xf)[:, :3]
        sig = (len(pts), float(pts[0, 0]) if len(pts) else 0.0)
        new = sig != self.last_sig
        self.last_sig = sig

        return SimpleNamespace(pts=pts, dist=dist, xf=xf, R=xf[:3, :3], origin=xf[3, :3].copy(),
                               hits_world=hits_world, new=new)
