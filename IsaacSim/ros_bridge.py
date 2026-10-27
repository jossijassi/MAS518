"""ROS 2 bridge between Isaac Sim and the controller PC. Isaac Sim plays the physical world: it
publishes what the sensors measure and accepts joint commands; everything else (tracking, planning)
runs outside, on the controller PC.

    bridge = RosJointBridge(robot_name="kr210", dof_names=robot.dof_names)
    bridge.spin_once()                              # every frame: deliver what has arrived
    bridge.latest_joint_targets()                   # [rad] in dof order, or None before the first command
    bridge.latest_riser_estimate()                  # (x, y) from the tracker node, or None
    bridge.publish_joint_states(t, positions, velocities)
    bridge.publish_laser_scan(t, scan)              # when scan.new

Topics (names in sim_config, {robot} = name from the robot YAML):
    subscribe  /kr210/joint_command   sensor_msgs/JointState      name[] + position[] (rad)
    subscribe  /riser/position        geometry_msgs/PointStamped  the tracker's estimate (world frame)
    publish    /kr210/joint_states    sensor_msgs/JointState      measured position + velocity
    publish    /scan                  sensor_msgs/LaserScan       the lidar, like the real RPLIDAR driver
    tf static  world -> lidar                                     from LIDAR_POS / LIDAR_ROT

The command message may list joints in any order and may leave some out; joints are matched by
name and missing ones keep their previous target.

rclpy comes from the ROS 2 install sourced in the shell (source /opt/ros/<distro>/setup.bash before
~/isaacsim/python.sh ...), and ROS_DOMAIN_ID must be the same on every machine."""
import math
import numpy as np
from isaacsim.core.utils.extensions import enable_extension

import sim_config as config


def quaternion_from_euler_xyz_deg(rot_xyz_deg):
    """[x, y, z, w] quaternion for a rotation given as Euler angles about x, then y, then z (degrees),
    the same convention as the *_ROT values in sim_config."""
    roll, pitch, yaw = (math.radians(v) for v in rot_xyz_deg)
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy]


def ros_time(sim_time):
    """builtin_interfaces/Time from a float number of seconds."""
    from builtin_interfaces.msg import Time
    stamp = Time()
    stamp.sec = int(sim_time)
    stamp.nanosec = int((sim_time - int(sim_time)) * 1e9)
    return stamp


class RosJointBridge:
    def __init__(self, robot_name, dof_names):
        enable_extension("isaacsim.ros2.bridge")
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState, LaserScan
        from geometry_msgs.msg import PointStamped, TransformStamped
        from tf2_ros import StaticTransformBroadcaster
        self.rclpy = rclpy
        self.JointState, self.LaserScan = JointState, LaserScan

        self.dof_names = list(dof_names)
        self.dof_index = {name: index for index, name in enumerate(self.dof_names)}
        self.targets = None                       # [rad] in dof order; None until the first command
        self.riser_estimate = None                # (x, y) world; None until the tracker node has spoken
        self.unknown_names_reported = set()
        self.commands_received = 0

        if not rclpy.ok():
            rclpy.init()
        self.node = Node(f"{robot_name}_isaac_bridge")
        self.command_topic = config.ROS_JOINT_COMMAND_TOPIC.format(robot=robot_name)
        self.state_topic = config.ROS_JOINT_STATE_TOPIC.format(robot=robot_name)

        self.command_subscription = self.node.create_subscription(JointState, self.command_topic,
                                                                  self._on_joint_command, 10)
        self.riser_subscription = self.node.create_subscription(PointStamped, config.ROS_RISER_TOPIC,
                                                                self._on_riser_estimate, 10)
        self.state_publisher = self.node.create_publisher(JointState, self.state_topic, 10)
        self.scan_publisher = self.node.create_publisher(LaserScan, config.ROS_SCAN_TOPIC, 10)

        # lidar pose, once: it is bolted to the rig, so a static transform is enough
        self.tf_broadcaster = StaticTransformBroadcaster(self.node)
        lidar_transform = TransformStamped()
        lidar_transform.header.stamp = self.node.get_clock().now().to_msg()
        lidar_transform.header.frame_id = config.ROS_WORLD_FRAME
        lidar_transform.child_frame_id = config.ROS_LIDAR_FRAME
        (lidar_transform.transform.translation.x, lidar_transform.transform.translation.y,
         lidar_transform.transform.translation.z) = (float(v) for v in config.LIDAR_POS)
        (lidar_transform.transform.rotation.x, lidar_transform.transform.rotation.y,
         lidar_transform.transform.rotation.z, lidar_transform.transform.rotation.w) = \
            quaternion_from_euler_xyz_deg(config.LIDAR_ROT)
        self.tf_broadcaster.sendTransform(lidar_transform)

        # LaserScan layout: N_BEAMS bins over the full circle, like the real RPLIDAR driver
        self.beam_count = config.N_BEAMS
        self.angle_min = -math.pi
        self.angle_increment = 2.0 * math.pi / self.beam_count

        print(f"ROS 2 bridge: subscribing {self.command_topic}, {config.ROS_RISER_TOPIC}; "
              f"publishing {self.state_topic}, {config.ROS_SCAN_TOPIC}; joints {self.dof_names}")

    # ---------------------------------------------------------------- incoming
    def _on_joint_command(self, message):
        """Stores the commanded angles, matched by joint name. Called from spin_once()."""
        if self.targets is None:
            self.targets = np.zeros(len(self.dof_names))
        for name, position in zip(message.name, message.position):
            index = self.dof_index.get(name)
            if index is None:
                if name not in self.unknown_names_reported:
                    print(f"ROS 2 bridge: ignoring unknown joint '{name}' (robot has {self.dof_names})")
                    self.unknown_names_reported.add(name)
                continue
            self.targets[index] = float(position)
        self.commands_received += 1

    def _on_riser_estimate(self, message):
        self.riser_estimate = np.array([message.point.x, message.point.y], dtype=float)

    def spin_once(self):
        """Processes everything that has arrived since the last call, without blocking the sim loop."""
        self.rclpy.spin_once(self.node, timeout_sec=0.0)

    def latest_joint_targets(self):
        """[rad] in dof order, or None before the first command."""
        return None if self.targets is None else self.targets.copy()

    def latest_riser_estimate(self):
        """(x, y) in the world frame from the tracker node, or None."""
        return None if self.riser_estimate is None else self.riser_estimate.copy()

    # ---------------------------------------------------------------- outgoing
    def publish_joint_states(self, sim_time, positions, velocities):
        message = self.JointState()
        message.header.stamp = ros_time(sim_time)
        message.name = self.dof_names
        message.position = [float(value) for value in positions]
        message.velocity = [float(value) for value in velocities]
        self.state_publisher.publish(message)

    def publish_laser_scan(self, sim_time, scan):
        """One LaserScan from the lidar's point cloud: the points are binned by azimuth in the lidar
        frame, each bin keeps its nearest hit, empty bins are +inf (= no return, as the RPLIDAR driver
        reports them). scan.pts are the hit points in the lidar frame, scan.dist their distances."""
        ranges = np.full(self.beam_count, np.inf)
        if len(scan.pts):
            azimuth = np.arctan2(scan.pts[:, 1], scan.pts[:, 0])
            bins = ((azimuth - self.angle_min) // self.angle_increment).astype(int) % self.beam_count
            np.minimum.at(ranges, bins, scan.dist)

        message = self.LaserScan()
        message.header.stamp = ros_time(sim_time)
        message.header.frame_id = config.ROS_LIDAR_FRAME
        message.angle_min = float(self.angle_min)
        message.angle_max = float(self.angle_min + self.angle_increment * (self.beam_count - 1))
        message.angle_increment = float(self.angle_increment)
        message.time_increment = float(1.0 / (config.SCAN_HZ * self.beam_count))
        message.scan_time = float(1.0 / config.SCAN_HZ)
        message.range_min = float(config.ROS_SCAN_RANGE_MIN)
        message.range_max = float(config.MAX_RANGE)
        message.ranges = ranges.tolist()
        self.scan_publisher.publish(message)

    def close(self):
        self.node.destroy_node()
        if self.rclpy.ok():
            self.rclpy.shutdown()