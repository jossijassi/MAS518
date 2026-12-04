"""Logs the riser position estimated by the C++ node riser_detector together with the ground truth,
so the accuracy of the detection can be evaluated after a run (see analyze_riser_estimate.py).

Used from run_sim.py, after the ROS 2 bridge has been created:

    estimate_logger = RiserEstimateLogger(ros, riser)   # after: ros = RosJointBridge(...)
    estimate_logger.count_scan(scan)                    # after: ros.publish_laser_scan(t, scan)
    estimate_logger.close()                             # at the end, before ros.close()

How it works:
    - It adds a subscription on /riser/position to the bridge's own ROS 2 node, so the callback runs
      whenever run_sim.py calls ros.spin_once(). No extra node or thread is needed.
    - riser_detector copies the header of the scan, so the timestamp of each estimate is the
      simulation time of the scan it was computed from. The riser motion is a deterministic function
      of time (RiserMotion.offset), so the ground truth is evaluated at exactly that time. Network
      delay and processing time therefore do not show up as position error.
    - The estimate arrives in the lidar frame. It is transformed to the world frame with the actual
      sensor-to-world transform of the lidar, taken from the latest scan.
    - Every row is written and flushed to CSV_PATH as soon as it arrives, so the log is kept even if
      the simulation is stopped with Ctrl+C or the window is closed abruptly.

Output: one CSV row per estimate. The column scans_published is the number of scans published so far,
so the last row gives the share of scans that produced an estimate."""
import csv
import os
import numpy as np

# ---------------------------------------------------------------------------- settings
CSV_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs", "riser_estimate.csv")
RISER_POSITION_TOPIC = "/riser/position"
LIDAR_FRAME_NAME = "lidar"              # frame_id the estimate has when it is still in the lidar frame
STATUS_EVERY_N_ESTIMATES = 100          # print a short status line this often, so it is visible that data arrives
COLUMN_NAMES = ["t", "truth_x", "truth_y", "estimate_x", "estimate_y", "frame_id", "scans_published"]


class RiserEstimateLogger:
    def __init__(self, ros_bridge, riser_motion):
        """ros_bridge: the RosJointBridge from ros_bridge.py. riser_motion: the RiserMotion from
        riser_motion.py, used to evaluate the ground truth position at any time."""
        from geometry_msgs.msg import PointStamped

        self.riser_motion = riser_motion
        self.lidar_to_world = None          # 4x4 row-major transform from the latest scan, None before the first scan
        self.scans_published = 0
        self.estimates_written = 0

        # open the file now and write the header, so rows can be appended as they arrive
        os.makedirs(os.path.dirname(CSV_PATH), exist_ok=True)
        self.csv_file = open(CSV_PATH, "w", newline="")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(COLUMN_NAMES)
        self.csv_file.flush()

        self.subscription = ros_bridge.node.create_subscription(
            PointStamped, RISER_POSITION_TOPIC, self._on_riser_position, 10)
        print(f"riser estimate logger: listening on {RISER_POSITION_TOPIC}, writing to {CSV_PATH}")

    def count_scan(self, scan):
        """Call once for every LaserScan that is published. Keeps the number of scans, so the share of
        scans that produced an estimate can be computed, and the lidar pose for the frame transform."""
        self.scans_published += 1
        self.lidar_to_world = scan.xf

    def _on_riser_position(self, message):
        """Writes one estimate together with the ground truth at the time of its scan."""
        if self.lidar_to_world is None or self.csv_file.closed:
            return                          # no scan published yet (lidar pose unknown), or already closed

        scan_time = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        estimate_in_message_frame = np.array([message.point.x, message.point.y, message.point.z], dtype=float)

        if message.header.frame_id == LIDAR_FRAME_NAME:
            # same convention as lidar_io.py: world_point = [x, y, z, 1] @ transform (row-major)
            estimate_world = (np.append(estimate_in_message_frame, 1.0) @ self.lidar_to_world)[:3]
        else:
            estimate_world = estimate_in_message_frame      # already in the world frame

        truth_world_xy = self.riser_motion.offset(scan_time)

        self.csv_writer.writerow([scan_time,
                                  float(truth_world_xy[0]), float(truth_world_xy[1]),
                                  float(estimate_world[0]), float(estimate_world[1]),
                                  message.header.frame_id, self.scans_published])
        self.csv_file.flush()
        self.estimates_written += 1

        if self.estimates_written % STATUS_EVERY_N_ESTIMATES == 0:
            error_mm = np.hypot(*(estimate_world[:2] - truth_world_xy)) * 1000
            print(f"riser estimate logger: {self.estimates_written} estimates logged, "
                  f"latest error {error_mm:.1f} mm")

    def close(self):
        """Closes the CSV file. The rows are already written, so this only reports the totals."""
        if not self.csv_file.closed:
            self.csv_file.close()
        print(f"riser estimate logger: {self.estimates_written} estimates from {self.scans_published} "
              f"scans in {CSV_PATH}")
