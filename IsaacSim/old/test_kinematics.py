"""Checks urdf_kinematics.py without Isaac Sim:  python3 test_kinematics.py

1. Jacobian: the analytic (geometric) Jacobian must match a finite-difference one.
2. IK round trip: for random joint vectors q, FK(q) -> IK -> q' must give the same tool pose.
3. Reach: a target outside the arm must come back as "not converged".

URDF_PATH: your robot. Leave as None to run on a small built-in 6-axis test arm."""
import os
import tempfile
import numpy as np
from urdf_kinematics import UrdfChain, rotation_error_vector

URDF_PATH = URDF_PATH = "/home/pc/MAS518/CAD/RobotArms/KR210_R3100_Ultra_CAD/kr210.urdf"                         # e.g. "/home/pc/MAS518/CAD/RobotArms/MyArm/robot.urdf"
TOOL_LINK = "tool0"
NUM_RANDOM_TESTS = 200

TEST_ARM_URDF = """<?xml version="1.0"?>
<robot name="test_arm">
  <link name="base_link"/>
  <link name="link1"/><link name="link2"/><link name="link3"/>
  <link name="link4"/><link name="link5"/><link name="link6"/><link name="tool0"/>
  <joint name="joint1" type="revolute"><parent link="base_link"/><child link="link1"/>
    <origin xyz="0 0 0.675" rpy="0 0 0"/><axis xyz="0 0 1"/><limit lower="-3.2" upper="3.2" velocity="2"/></joint>
  <joint name="joint2" type="revolute"><parent link="link1"/><child link="link2"/>
    <origin xyz="0.35 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/><limit lower="-2.4" upper="1.5" velocity="2"/></joint>
  <joint name="joint3" type="revolute"><parent link="link2"/><child link="link3"/>
    <origin xyz="0 0 1.15" rpy="0 0 0"/><axis xyz="0 1 0"/><limit lower="-2.0" upper="2.7" velocity="2"/></joint>
  <joint name="joint4" type="revolute"><parent link="link3"/><child link="link4"/>
    <origin xyz="0 0 0.041" rpy="0 0 0"/><axis xyz="1 0 0"/><limit lower="-6.1" upper="6.1" velocity="3"/></joint>
  <joint name="joint5" type="revolute"><parent link="link4"/><child link="link5"/>
    <origin xyz="1.2 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/><limit lower="-2.2" upper="2.2" velocity="3"/></joint>
  <joint name="joint6" type="revolute"><parent link="link5"/><child link="link6"/>
    <origin xyz="0.215 0 0" rpy="0 0 0"/><axis xyz="1 0 0"/><limit lower="-6.1" upper="6.1" velocity="3"/></joint>
  <joint name="tool_joint" type="fixed"><parent link="link6"/><child link="tool0"/>
    <origin xyz="0.1 0 0" rpy="0 1.5708 0"/></joint>
</robot>
"""


def finite_difference_jacobian(chain, q, step=1e-6):
    pose_now = chain.tool_transform(q)
    jacobian = np.zeros((6, chain.num_dofs))
    for i in range(chain.num_dofs):
        q_moved = q.copy()
        q_moved[i] += step
        pose_moved = chain.tool_transform(q_moved)
        jacobian[:3, i] = (pose_moved[:3, 3] - pose_now[:3, 3]) / step
        rotation_delta, _ = rotation_error_vector(pose_moved[:3, :3], pose_now[:3, :3])
        jacobian[3:, i] = rotation_delta / step
    return jacobian


def main():
    urdf_path = URDF_PATH
    if urdf_path is None:
        urdf_path = os.path.join(tempfile.gettempdir(), "test_arm.urdf")
        with open(urdf_path, "w") as f:
            f.write(TEST_ARM_URDF)
        print("using the built-in test arm")

    chain = UrdfChain(urdf_path, TOOL_LINK)
    print(f"robot '{chain.robot_name}': {chain.base_link} -> {chain.tool_link}, "
          f"{chain.num_dofs} dofs {chain.joint_names}")
    rng = np.random.default_rng(0)

    # 1. Jacobian check
    worst = 0.0
    for _ in range(NUM_RANDOM_TESTS):
        q = rng.uniform(chain.q_lower, chain.q_upper)
        gap = np.abs(chain.jacobian(q) - finite_difference_jacobian(chain, q)).max()
        worst = max(worst, gap)
    print(f"1. jacobian vs finite differences: worst gap {worst:.2e}  ->  {'OK' if worst < 1e-4 else 'FAIL'}")

    # 2. IK round trip
    failures = 0
    worst_position, worst_rotation = 0.0, 0.0
    for _ in range(NUM_RANDOM_TESTS):
        q_true = rng.uniform(chain.q_lower, chain.q_upper)
        target = chain.tool_transform(q_true)
        # the controller's seeds: last solution (here: near the truth), home, and a few random ones
        q_seed = np.clip(q_true + rng.normal(0, 0.3, chain.num_dofs), chain.q_lower, chain.q_upper)
        q_home = (chain.q_lower + chain.q_upper) / 2
        seeds = [q_seed, q_home] + [rng.uniform(chain.q_lower, chain.q_upper) for _ in range(3)]
        q_found, converged, position_error, rotation_error = chain.solve_ik_multi_seed(target, seeds)
        if not converged:
            failures += 1
        worst_position = max(worst_position, position_error)
        worst_rotation = max(worst_rotation, rotation_error)
    print(f"2. IK round trip: {NUM_RANDOM_TESTS - failures}/{NUM_RANDOM_TESTS} converged, "
          f"worst residual {worst_position * 1000:.3f} mm / {np.degrees(worst_rotation):.3f} deg  "
          f"->  {'OK' if failures == 0 else 'CHECK'}")

    # 3. unreachable target
    far_target = np.eye(4)
    far_target[:3, 3] = [100.0, 0.0, 0.0]
    _, converged, position_error, _ = chain.solve_ik(far_target, np.zeros(chain.num_dofs))
    print(f"3. unreachable target reported: {'OK' if not converged else 'FAIL'} "
          f"(residual {position_error:.1f} m)")


if __name__ == "__main__":
    main()
