"""Adds joint position limits to a URDF that lacks them (typical for SolidWorks/CAD exports), so that
Isaac's Lula IK accepts it. Walks the kinematic chain from the root link outward and assigns one
entry of JOINT_LIMITS_DEG per movable joint, in that order. 'continuous' joints become 'revolute'.

    python3 fix_urdf_limits.py          -> rewrites URDF_PATH in place (a .bak copy is kept)
"""
import math
import shutil
import xml.etree.ElementTree as ElementTree

URDF_PATH = "/home/pc/MAS518/CAD/RobotArms/KR210_R3100_Ultra_CAD/kr210.urdf"

# KR 210 R3100 ultra datasheet, (lower, upper) in degrees, base joint first.
# Symmetric on A2/A3 because the CAD export's axis signs are unknown; tighten later if needed.
JOINT_LIMITS_DEG = [
    (-185.0, 185.0),    # A1
    (-140.0, 140.0),    # A2   (datasheet: -140 .. -5 in KUKA sign convention)
    (-155.0, 155.0),    # A3   (datasheet: -120 .. 155)
    (-350.0, 350.0),    # A4
    (-125.0, 125.0),    # A5
    (-350.0, 350.0),    # A6
]
JOINT_SPEEDS_DEG = [105.0, 107.0, 114.0, 179.0, 172.0, 219.0]     # [deg/s] datasheet
JOINT_EFFORT = 10000.0                                            # [N m] placeholder, must be > 0


def movable_joints_in_chain_order(robot):
    """Joint elements from the root link outward (breadth first), movable ones only."""
    joints = robot.findall("joint")
    child_links = {joint.find("child").get("link") for joint in joints}
    root_links = [link.get("name") for link in robot.findall("link") if link.get("name") not in child_links]
    if len(root_links) != 1:
        raise ValueError(f"expected one root link, found {root_links}")

    joints_by_parent = {}
    for joint in joints:
        joints_by_parent.setdefault(joint.find("parent").get("link"), []).append(joint)

    ordered = []
    frontier = [root_links[0]]
    while frontier:
        link = frontier.pop(0)
        for joint in joints_by_parent.get(link, []):
            if joint.get("type") in ("revolute", "continuous", "prismatic"):
                ordered.append(joint)
            frontier.append(joint.find("child").get("link"))
    return ordered


def main():
    shutil.copy(URDF_PATH, URDF_PATH + ".bak")
    tree = ElementTree.parse(URDF_PATH)
    robot = tree.getroot()

    joints = movable_joints_in_chain_order(robot)
    if len(joints) != len(JOINT_LIMITS_DEG):
        raise ValueError(f"URDF has {len(joints)} movable joints, JOINT_LIMITS_DEG has {len(JOINT_LIMITS_DEG)}: "
                         f"{[joint.get('name') for joint in joints]}")

    for joint, (lower_deg, upper_deg), speed_deg in zip(joints, JOINT_LIMITS_DEG, JOINT_SPEEDS_DEG):
        if joint.get("type") == "continuous":
            joint.set("type", "revolute")
        limit = joint.find("limit")
        if limit is None:
            limit = ElementTree.SubElement(joint, "limit")
        limit.set("lower", f"{math.radians(lower_deg):.4f}")
        limit.set("upper", f"{math.radians(upper_deg):.4f}")
        limit.set("velocity", f"{math.radians(speed_deg):.4f}")
        limit.set("effort", f"{JOINT_EFFORT}")
        print(f"  {joint.get('name'):12s} {lower_deg:+7.1f} .. {upper_deg:+7.1f} deg")

    tree.write(URDF_PATH, xml_declaration=True, encoding="utf-8")
    print("wrote", URDF_PATH, "(backup in .bak)")


if __name__ == "__main__":
    main()
