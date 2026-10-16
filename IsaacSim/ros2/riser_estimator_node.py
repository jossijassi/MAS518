#!/usr/bin/env python3
"""ROS 2 node: lidar point cloud in -> riser center out.

  sub  /lidar/points            sensor_msgs/PointCloud2   (or LaserScan, input_type:=laserscan)
  pub  /riser/position          geometry_msgs/PointStamped   estimated center, target_frame
  pub  /riser/velocity          geometry_msgs/Vector3Stamped Kalman velocity [m/s]
  pub  /riser/predicted_path    nav_msgs/Path                next pred_sec seconds
  pub  /riser/status            std_msgs/String              tracker diagnostics (JSON)

Points are transformed into target_frame (default well_center) with tf2, then handed to the same
RiserTracker that the simulation uses (background mask, clustering, circle fit, Kalman filter).
Time comes from the message stamps, so it works with sim time and with a real sensor.

Run (ROS 2 sourced, from the IsaacSim folder):
  python3 ros2/riser_estimator_node.py --ros-args -p use_sim_time:=true
"""
import json
import os
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.duration import Duration
from sensor_msgs.msg import PointCloud2, LaserScan
from geometry_msgs.msg import PointStamped, Vector3Stamped, PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from riser_tracker import RiserTracker      # noqa: E402
import pointcloud as pc                     # noqa: E402


def stamp_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class RiserEstimatorNode(Node):
    def __init__(self):
        super().__init__("riser_estimator")
        p = self.declare_parameter
        self.input_topic = p("input_topic", "/lidar/points").value
        self.input_type = p("input_type", "pointcloud").value          # pointcloud | laserscan
        self.target_frame = p("target_frame", "well_center").value
        radius = p("riser_radius", 1.5494 / 2.0).value                 # [m]
        self.z_min = p("z_min", -np.inf).value                         # keep points in this z band
        self.z_max = p("z_max", np.inf).value                          # (target frame), 3D lidar
        self.n_pred = p("n_pred", 20).value
        self.tracker = RiserTracker(radius,
                                    init_xy=tuple(p("init_xy", [0.0, 0.0]).value),
                                    gate_r=p("gate_r", 1.0).value,
                                    trail_sec=p("trail_sec", 5.0).value,
                                    pred_sec=p("pred_sec", 1.0).value,
                                    min_pts=p("min_pts", 8).value,
                                    max_rms=p("max_rms", 0.03).value,
                                    sigma_jerk=p("sigma_jerk", 0.5).value)

        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.pub_pos = self.create_publisher(PointStamped, "/riser/position", 10)
        self.pub_vel = self.create_publisher(Vector3Stamped, "/riser/velocity", 10)
        self.pub_path = self.create_publisher(Path, "/riser/predicted_path", 10)
        self.pub_status = self.create_publisher(String, "/riser/status", 10)

        msg_type, cb = ((LaserScan, self.on_scan) if self.input_type == "laserscan"
                        else (PointCloud2, self.on_cloud))
        self.create_subscription(msg_type, self.input_topic, cb, qos_profile_sensor_data)
        self.n_msgs = 0
        self.get_logger().info(f"riser_estimator: {self.input_topic} ({self.input_type}) -> /riser/position "
                               f"in '{self.target_frame}', radius {radius:.3f} m")

    # ---------- input ----------
    def on_cloud(self, msg):
        names = {f.name: f for f in msg.fields}
        if not all(k in names for k in "xyz"):
            self.get_logger().error("PointCloud2 without x/y/z fields", throttle_duration_sec=5.0)
            return
        P = pc.unpack_xyz(msg.data, msg.point_step, [names[k].offset for k in "xyz"],
                          msg.width * msg.height, msg.is_bigendian)
        self.process(msg.header, P)

    def on_scan(self, msg):
        P = pc.scan_to_xy(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)
        self.process(msg.header, P)

    # ---------- estimation ----------
    def process(self, header, P_sensor):
        try:
            tf = self.tf_buf.lookup_transform(self.target_frame, header.frame_id, Time())   # static mount
        except TransformException as e:
            self.get_logger().warn(f"no transform {header.frame_id} -> {self.target_frame}: {e}",
                                   throttle_duration_sec=2.0)
            return
        q, tr = tf.transform.rotation, tf.transform.translation
        R = pc.quat_to_matrix(q.x, q.y, q.z, q.w)
        origin = np.array([tr.x, tr.y, tr.z])
        P = pc.transform_points(P_sensor, R, origin)
        P = P[(P[:, 2] >= self.z_min) & (P[:, 2] <= self.z_max)]

        t = stamp_sec(header.stamp)
        est = self.tracker.update(t, P[:, :2], origin[:2])
        self.n_msgs += 1

        st = dict(self.tracker.stats, locked=self.tracker.locked,
                  rms=None if self.tracker.last_rms is None else round(self.tracker.last_rms, 4))
        self.pub_status.publish(String(data=json.dumps(st, default=str)))
        if est is None:
            return

        z = float(origin[2])                                   # center at the scan height
        out = PointStamped()
        out.header.stamp, out.header.frame_id = header.stamp, self.target_frame
        out.point.x, out.point.y, out.point.z = float(est[0]), float(est[1]), z
        self.pub_pos.publish(out)

        v = self.tracker.velocity()
        if v is not None:
            vm = Vector3Stamped()
            vm.header = out.header
            vm.vector.x, vm.vector.y = float(v[0]), float(v[1])
            self.pub_vel.publish(vm)

        pred = self.tracker.predict(t, n=self.n_pred)
        if pred is not None:
            path = Path()
            path.header = out.header
            for k, xy in enumerate(pred):
                ps = PoseStamped()
                ps.header.frame_id = self.target_frame
                ps.header.stamp = (Time.from_msg(header.stamp)
                                   + Duration(seconds=self.tracker.pred_sec * k / max(len(pred) - 1, 1))
                                   ).to_msg()
                ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = float(xy[0]), float(xy[1]), z
                ps.pose.orientation.w = 1.0
                path.poses.append(ps)
            self.pub_path.publish(path)

        if self.n_msgs % 50 == 0:
            self.get_logger().info(f"t={t:7.2f}s  est=({est[0]:+.3f},{est[1]:+.3f})  {st}")


def main():
    rclpy.init()
    node = RiserEstimatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
