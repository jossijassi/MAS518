"""Test sender for the Isaac Sim arm bridge: publishes joint angles on the command topic and prints
what comes back on the state topic. Runs on any machine with ROS 2 and the same ROS_DOMAIN_ID.

    source /opt/ros/jazzy/setup.bash
    export ROS_DOMAIN_ID=518            # same as the Isaac Sim machine
    python3 test_joint_command.py

MODE selects what is sent:
    "pose"    one fixed pose (POSE_DEG), published repeatedly
    "sweep"   every joint swings slowly around POSE_DEG with amplitude SWEEP_AMPLITUDE_DEG
    "list"    steps through POSES_DEG, holding each for HOLD_SECONDS

All angles here are in degrees; the message carries radians, which is what the bridge expects."""
import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

# ---------------- settings ----------------
ROBOT_NAME = "kr210"
COMMAND_TOPIC = f"/{ROBOT_NAME}/joint_command"
STATE_TOPIC = f"/{ROBOT_NAME}/joint_states"
JOINT_NAMES = ["R_B1B2", "R_B2A1", "R_A1A2", "R_A2A3", "R_A3A4", "R_A4TA"]   # as printed by the bridge

MODE = "list"                              # "pose" | "sweep" | "list"
PUBLISH_HZ = 20.0                           # command rate
POSE_DEG = [0.0, -30.0, 30.0, 0.0, 0.0, 0.0]        # base pose (and the "pose" mode target)
SWEEP_AMPLITUDE_DEG = [20.0, 20.0, 20.0, 20.0, 20.0, 20.0]
SWEEP_PERIOD_SECONDS = 8.0
POSES_DEG = [                               # "list" mode
  # [ Base, Sholder,  Elbow, ForeArm, Wrist, Tool] 
    [ 60.0,     0.0,    0.0,   -90.0,   0.0, -0.0],
    [  0.0,   120.0, -120.0,     0.0,   0.0,  0.0],
    [-60.0,     0.0,    0.0,    90.0,   0.0,  0.0],
    [  0.0,   120.0, -120.0,     0.0,   0.0,  0.0],
]
HOLD_SECONDS = 4.0
PRINT_STATE_EVERY_SECONDS = 1.0


class JointCommandTester(Node):
    def __init__(self):
        super().__init__("joint_command_tester")
        self.publisher = self.create_publisher(JointState, COMMAND_TOPIC, 10)
        self.subscription = self.create_subscription(JointState, STATE_TOPIC, self._on_joint_state, 10)
        self.timer = self.create_timer(1.0 / PUBLISH_HZ, self._publish_command)
        self.start_time = time.monotonic()
        self.last_state_print = 0.0
        self.states_received = 0
        self.get_logger().info(f"publishing {COMMAND_TOPIC} at {PUBLISH_HZ} Hz, mode '{MODE}'; "
                               f"listening on {STATE_TOPIC}")

    def _target_deg(self, elapsed_seconds):
        """Joint angles [deg] to send at this moment, according to MODE."""
        if MODE == "pose":
            return list(POSE_DEG)
        if MODE == "sweep":
            phase = 2.0 * math.pi * elapsed_seconds / SWEEP_PERIOD_SECONDS
            return [base + amplitude * math.sin(phase) for base, amplitude in zip(POSE_DEG, SWEEP_AMPLITUDE_DEG)]
        if MODE == "list":
            index = int(elapsed_seconds // HOLD_SECONDS) % len(POSES_DEG)
            return list(POSES_DEG[index])
        raise ValueError(f"unknown MODE {MODE}")

    def _publish_command(self):
        elapsed_seconds = time.monotonic() - self.start_time
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = JOINT_NAMES
        message.position = [math.radians(angle) for angle in self._target_deg(elapsed_seconds)]
        self.publisher.publish(message)

    def _on_joint_state(self, message):
        """Prints the measured angles once a second so you can compare with what was sent."""
        self.states_received += 1
        now = time.monotonic()
        if now - self.last_state_print < PRINT_STATE_EVERY_SECONDS:
            return
        self.last_state_print = now
        measured_deg = [math.degrees(value) for value in message.position]
        sent_deg = self._target_deg(now - self.start_time)
        pairs = "  ".join(f"{name}: {sent:+6.1f}->{measured:+6.1f}"
                          for name, sent, measured in zip(message.name, sent_deg, measured_deg))
        self.get_logger().info(f"sent->measured [deg]  {pairs}")


def main():
    rclpy.init()
    node = JointCommandTester()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.states_received == 0:
            print("no joint states received - is Isaac Sim running with the bridge, same ROS_DOMAIN_ID, same network?")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
