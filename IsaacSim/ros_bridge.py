"""ROS 2 bridge for the arm: joint angles in, joint states out. No IK/FK here - whoever publishes
the command decides the angles.

    bridge = RosJointBridge(robot_name="kr210", dof_names=robot.dof_names)
    bridge.spin_once()                        # every frame: receive what has arrived
    targets = bridge.latest_joint_targets()   # [rad] in dof order, or None if nothing received yet
    bridge.publish_joint_states(t, positions, velocities)

Topics (names from sim_config, defaults shown):
    subscribe  /kr210/joint_command   sensor_msgs/JointState   name[] + position[] (rad); velocity/effort ignored
    publish    /kr210/joint_states    sensor_msgs/JointState   measured position + velocity, every frame

The command message may list the joints in any order and may leave some out; joints are matched by
name and missing ones keep their previous target. Names not in the robot are reported once and ignored.

rclpy comes from the ROS 2 install that is sourced in the shell (source /opt/ros/<distro>/setup.bash
before ~/isaacsim/python.sh ...). The isaacsim.ros2.bridge extension is enabled first so Isaac's own
ROS 2 libraries are found if no system ROS 2 is sourced."""
import numpy as np
from isaacsim.core.utils.extensions import enable_extension

import sim_config as config


class RosJointBridge:
    def __init__(self, robot_name, dof_names):
        enable_extension("isaacsim.ros2.bridge")
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        self.rclpy = rclpy
        self.JointState = JointState

        self.dof_names = list(dof_names)
        self.dof_index = {name: index for index, name in enumerate(self.dof_names)}
        self.targets = None                       # [rad] in dof order; None until the first command
        self.unknown_names_reported = set()
        self.commands_received = 0

        if not rclpy.ok():
            rclpy.init()
        self.node = Node(f"{robot_name}_isaac_bridge")
        self.command_topic = config.ROS_JOINT_COMMAND_TOPIC.format(robot=robot_name)
        self.state_topic = config.ROS_JOINT_STATE_TOPIC.format(robot=robot_name)
        self.command_subscription = self.node.create_subscription(JointState, self.command_topic,
                                                                  self._on_joint_command, 10)
        self.state_publisher = self.node.create_publisher(JointState, self.state_topic, 10)
        print(f"ROS 2 bridge: subscribing {self.command_topic}, publishing {self.state_topic}, "
              f"joints {self.dof_names}")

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

    def spin_once(self):
        """Processes everything that has arrived since the last call, without blocking the sim loop."""
        self.rclpy.spin_once(self.node, timeout_sec=0.0)

    def latest_joint_targets(self):
        """[rad] in dof order, or None before the first command."""
        return None if self.targets is None else self.targets.copy()

    # ---------------------------------------------------------------- outgoing
    def publish_joint_states(self, sim_time, positions, velocities):
        message = self.JointState()
        message.header.stamp.sec = int(sim_time)
        message.header.stamp.nanosec = int((sim_time - int(sim_time)) * 1e9)
        message.name = self.dof_names
        message.position = [float(value) for value in positions]
        message.velocity = [float(value) for value in velocities]
        self.state_publisher.publish(message)

    def close(self):
        self.node.destroy_node()
        if self.rclpy.ok():
            self.rclpy.shutdown()
