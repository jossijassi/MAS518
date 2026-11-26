"""Writes a URDF for the KUKA KR 210 R3100 ultra (KR QUANTEC) from its datasheet geometry.

    python3 make_kr210_urdf.py          -> writes OUTPUT_PATH

Kinematic layout (same as the ROS-Industrial KUKA packages, which the Isaac URDF importer and
our urdf_kinematics.py both understand):

    base_link --A1--> link_1 --A2--> link_2 --A3--> link_3 --A4--> link_4 --A5--> link_5 --A6--> link_6 --fixed--> tool0

    A1 vertical axis at the base, A2_HEIGHT above the floor
    A2 horizontal axis, A1_TO_A2 in front of A1
    A3 horizontal axis, UPPER_ARM above A2
    A4 along the forearm, A3_TO_A4_DROP below A3
    A5 horizontal axis, FOREARM in front of A4
    A6 along the flange, WRIST_TO_FLANGE in front of A5; tool0 is the flange face, z pointing out

Zero pose: upper arm vertical, forearm horizontal pointing +x. Joint signs follow URDF axes,
and match KUKA's teach-pendant signs: A2 negative = arm forward/down, A3 positive = forearm up.

VERIFY THE LENGTHS against your CAD before trusting the model: the values below are the datasheet
values as I know them; measure A2_HEIGHT, A1_TO_A2, UPPER_ARM, FOREARM, WRIST_TO_FLANGE in SolidWorks."""
import os

# ---------------- geometry [m] ----------------
A2_HEIGHT        = 0.675        # floor -> A2 axis
A1_TO_A2         = 0.350        # A1 axis -> A2 axis, horizontal
UPPER_ARM        = 1.150        # A2 axis -> A3 axis
A3_TO_A4_DROP    = 0.041        # A3 axis -> A4 axis, vertical offset (down)
FOREARM          = 1.600        # A4/A3 -> A5 axis, horizontal   (R2700 extra: 1.200, R3100 ultra: 1.600)
WRIST_TO_FLANGE  = 0.215        # A5 axis -> flange face

# ---------------- joint limits [deg] and speeds [deg/s] (datasheet) ----------------
LIMITS_DEG = {                  # (lower, upper) in URDF axis sign convention
    "joint_a1": (-185.0, 185.0),
    "joint_a2": (-140.0, 5.0),
    "joint_a3": (-120.0, 155.0),
    "joint_a4": (-350.0, 350.0),
    "joint_a5": (-125.0, 125.0),
    "joint_a6": (-350.0, 350.0),
}
SPEEDS_DEG = {"joint_a1": 105, "joint_a2": 107, "joint_a3": 114, "joint_a4": 179, "joint_a5": 172, "joint_a6": 219}
EFFORT = 10000.0                # [N m] placeholder, the importer needs a number

# ---------------- visual meshes (relative to the URDF file); None = no visual ----------------
MESH_DIR = "meshes"
MESHES = {                      # one STL per link, in the link's own frame, in meters
    "base_link": "base_link.stl",
    "link_1": "link_1.stl",
    "link_2": "link_2.stl",
    "link_3": "link_3.stl",
    "link_4": "link_4.stl",
    "link_5": "link_5.stl",
    "link_6": "link_6.stl",
}
MESH_SCALE = "0.001 0.001 0.001"   # STL exported in mm -> meters

# ---------------- link masses [kg] (rough, for the dynamics) ----------------
MASSES = {"base_link": 300, "link_1": 250, "link_2": 180, "link_3": 120, "link_4": 60, "link_5": 20, "link_6": 5}

OUTPUT_PATH = "/home/pc/MAS518/CAD/RobotArms/KR210_R3100_Ultra_CAD/kr210.urdf"


def link_xml(name):
    mesh = MESHES.get(name)
    visual = ""
    if mesh:
        visual = f"""
    <visual>
      <geometry><mesh filename="{MESH_DIR}/{mesh}" scale="{MESH_SCALE}"/></geometry>
    </visual>
    <collision>
      <geometry><mesh filename="{MESH_DIR}/{mesh}" scale="{MESH_SCALE}"/></geometry>
    </collision>"""
    mass = MASSES.get(name, 1.0)
    return f"""  <link name="{name}">
    <inertial>
      <mass value="{mass}"/>
      <inertia ixx="{mass * 0.05:.3f}" iyy="{mass * 0.05:.3f}" izz="{mass * 0.05:.3f}" ixy="0" ixz="0" iyz="0"/>
    </inertial>{visual}
  </link>
"""


def joint_xml(name, parent, child, xyz, axis):
    import math
    lower, upper = (math.radians(v) for v in LIMITS_DEG[name])
    velocity = math.radians(SPEEDS_DEG[name])
    return f"""  <joint name="{name}" type="revolute">
    <parent link="{parent}"/>
    <child link="{child}"/>
    <origin xyz="{xyz}" rpy="0 0 0"/>
    <axis xyz="{axis}"/>
    <limit lower="{lower:.4f}" upper="{upper:.4f}" effort="{EFFORT}" velocity="{velocity:.4f}"/>
  </joint>
"""


def main():
    parts = ['<?xml version="1.0"?>\n<robot name="kr210_r3100_ultra">\n']
    for link in ["base_link", "link_1", "link_2", "link_3", "link_4", "link_5", "link_6"]:
        parts.append(link_xml(link))
    parts.append('  <link name="tool0"/>\n')

    parts.append(joint_xml("joint_a1", "base_link", "link_1", f"0 0 {A2_HEIGHT}", "0 0 -1"))
    parts.append(joint_xml("joint_a2", "link_1", "link_2", f"{A1_TO_A2} 0 0", "0 -1 0"))
    parts.append(joint_xml("joint_a3", "link_2", "link_3", f"0 0 {UPPER_ARM}", "0 -1 0"))
    parts.append(joint_xml("joint_a4", "link_3", "link_4", f"0 0 {-A3_TO_A4_DROP}", "-1 0 0"))
    parts.append(joint_xml("joint_a5", "link_4", "link_5", f"{FOREARM} 0 0", "0 -1 0"))
    parts.append(joint_xml("joint_a6", "link_5", "link_6", f"{WRIST_TO_FLANGE} 0 0", "-1 0 0"))
    # flange: tool0 z points out of the flange (ROS-Industrial convention)
    parts.append("""  <joint name="joint_a6-tool0" type="fixed">
    <parent link="link_6"/>
    <child link="tool0"/>
    <origin xyz="0 0 0" rpy="0 1.5708 0"/>
  </joint>
""")
    parts.append("</robot>\n")

    os.makedirs(os.path.dirname(OUTPUT_PATH), exist_ok=True)
    with open(OUTPUT_PATH, "w") as f:
        f.write("".join(parts))
    print("wrote", OUTPUT_PATH)


if __name__ == "__main__":
    main()
