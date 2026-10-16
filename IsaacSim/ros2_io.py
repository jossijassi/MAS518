"""Publishes the simulated sensors to ROS 2 so the estimator runs as a normal ROS 2 node,
exactly as it would on the real rig:

  /clock                     rosgraph_msgs/Clock          sim time (use_sim_time:=true)
  /lidar/points              sensor_msgs/PointCloud2      lidar hits in the lidar frame (FOV filtered)
  /tf_static                 well_center -> lidar         lidar mount (from the sensor pose)
  /tf                        well_center -> tool_camera   camera pose, follows the arm
  /tool_camera/image_raw     sensor_msgs/Image            rgb8
  /tool_camera/camera_info   sensor_msgs/CameraInfo
  /riser/ground_truth        geometry_msgs/PointStamped   true riser center, ONLY for evaluation

Uses rclpy from inside Isaac Sim: enable the ROS 2 bridge extension before importing this module
(run_sim.py does it) and start Isaac Sim with the ROS environment set (see README, ROS 2)."""
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from builtin_interfaces.msg import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField, Image, CameraInfo
from geometry_msgs.msg import PointStamped, TransformStamped
from tf2_msgs.msg import TFMessage

import sim_config as C
import pointcloud as pc


def to_stamp(t):
    sec = int(np.floor(t))
    return Time(sec=sec, nanosec=int(round((t - sec) * 1e9)) % 1_000_000_000)


def make_tf(stamp, parent, child, R, p):
    q = pc.matrix_to_quat(R)
    m = TransformStamped()
    m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, parent, child
    m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = map(float, p)
    (m.transform.rotation.x, m.transform.rotation.y,
     m.transform.rotation.z, m.transform.rotation.w) = map(float, q)
    return m


class SimRosPublisher:
    def __init__(self, cam=None):
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node("isaac_riser_sim")
        self.cam = cam
        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                                history=HistoryPolicy.KEEP_LAST)
        static_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        n = self.node
        self.pub_clock = n.create_publisher(Clock, "/clock", 10)
        self.pub_cloud = n.create_publisher(PointCloud2, C.ROS_LIDAR_TOPIC, sensor_qos)
        self.pub_tf_static = n.create_publisher(TFMessage, "/tf_static", static_qos)
        self.pub_tf = n.create_publisher(TFMessage, "/tf", 10)
        self.pub_truth = n.create_publisher(PointStamped, "/riser/ground_truth", 10)
        if cam is not None:
            self.pub_img = n.create_publisher(Image, C.ROS_CAM_TOPIC + "/image_raw", sensor_qos)
            self.pub_info = n.create_publisher(CameraInfo, C.ROS_CAM_TOPIC + "/camera_info", sensor_qos)
        self.static_sent = False
        self.last_img_t = -np.inf
        print(f"ROS 2: publishing {C.ROS_LIDAR_TOPIC}, /tf, /clock, /riser/ground_truth"
              + (f", {C.ROS_CAM_TOPIC}/*" if cam is not None else ""))

    # ---------- per frame ----------
    def publish_clock(self, t):
        self.pub_clock.publish(Clock(clock=to_stamp(t)))
        rclpy.spin_once(self.node, timeout_sec=0.0)

    def publish_scan(self, t, scan):
        """scan from LidarReader.read(): pts in the lidar frame, xf = row-major sensor -> world."""
        stamp = to_stamp(t)
        if not self.static_sent:
            # lidar is fixed on the rig: world = p @ xf[:3,:3] + xf[3,:3]  ->  R = xf[:3,:3].T
            self.pub_tf_static.publish(TFMessage(transforms=[
                make_tf(stamp, C.ROS_WORLD_FRAME, C.ROS_LIDAR_FRAME, scan.xf[:3, :3].T, scan.xf[3, :3])]))
            self.static_sent = True

        data, step = pc.pack_xyz(scan.pts)
        msg = PointCloud2()
        msg.header.stamp, msg.header.frame_id = stamp, C.ROS_LIDAR_FRAME
        msg.height, msg.width = 1, len(scan.pts)
        msg.fields = [PointField(name=nm, offset=o, datatype=d, count=c) for nm, o, d, c in pc.xyz_fields()]
        msg.is_bigendian, msg.point_step, msg.row_step = False, step, step * len(scan.pts)
        msg.is_dense = True
        msg.data = data
        self.pub_cloud.publish(msg)

    def publish_truth(self, t, truth_xy):
        m = PointStamped()
        m.header.stamp, m.header.frame_id = to_stamp(t), C.ROS_WORLD_FRAME
        m.point.x, m.point.y, m.point.z = float(truth_xy[0]), float(truth_xy[1]), float(C.LIDAR_POS[2])
        self.pub_truth.publish(m)

    def publish_camera(self, t, img):
        """img: HxWx3 uint8 from ToolCamera.read(). Rate limited to CAM_HZ."""
        if self.cam is None or img is None or t - self.last_img_t < 1.0 / C.CAM_HZ - 1e-6:
            return
        self.last_img_t = t
        stamp = to_stamp(t)

        # camera pose, ROS optical axes (+z forward, +x right, +y down)
        pos, q_wxyz = self.cam.cam.get_world_pose(camera_axes="ros")
        w, x, y, z = [float(v) for v in q_wxyz]
        self.pub_tf.publish(TFMessage(transforms=[
            make_tf(stamp, C.ROS_WORLD_FRAME, C.ROS_CAM_FRAME, pc.quat_to_matrix(x, y, z, w), pos)]))

        h, w_px = img.shape[:2]
        im = Image()
        im.header.stamp, im.header.frame_id = stamp, C.ROS_CAM_FRAME
        im.height, im.width, im.encoding, im.is_bigendian = h, w_px, "rgb8", 0
        im.step = 3 * w_px
        im.data = np.ascontiguousarray(img, dtype=np.uint8).tobytes()
        self.pub_img.publish(im)

        info = CameraInfo()
        info.header = im.header
        info.height, info.width = h, w_px
        K = np.asarray(self.cam.cam.get_intrinsics_matrix(), dtype=float)
        info.k = K.reshape(-1).tolist()
        info.p = np.c_[K, np.zeros(3)].reshape(-1).tolist()
        info.r = np.eye(3).reshape(-1).tolist()
        info.distortion_model, info.d = "plumb_bob", [0.0] * 5
        self.pub_info.publish(info)

    def shutdown(self):
        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
