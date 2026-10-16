"""All tunable constants for the riser-tracking simulation.
World origin = well center at deck level. All positions are offsets from it, in meters."""
import numpy as np

# ---------------- models ----------------
MODEL_DIR = "/home/pc/MAS518/CAD"
RISER_STL = f"{MODEL_DIR}/Riser/Riser.stl"
WELL_STL  = f"{MODEL_DIR}/WellCenter/WellCenter.stl"
STL_SCALE = 1.0                         # 1.0 if the STL is in meters

# ---------------- riser stack ----------------
N_RISER_PARTS  = 10
RISER_PART_H   = 12.60                  # stack pitch [m]
RISER_Z0       = -0.75                  # z of first part relative to deck (STL origin compensation)
RISER_PART_ROT = (0, 0, 90)             # per-part rotation to get the STL upright
RISER_RADIUS   = 1.5494 / 2.0           # pipe radius [m]; None = estimate from bounding box

# riser appearance: hide the stack, keep a thin band at the lidar's scan height for the sensor
TRANSLUCENT = False
BAND_HEIGHT = 0.1                       # [m]
BAND_WALL   = 0.02                      # [m]

# ---------------- static equipment ----------------
WELL_Z0 = 0.0                           # STL origin compensation

# ---------------- riser motion (offset from well center) ----------------
R_MAX  = 1.0                            # max radial offset [m]
N_COMP = 3                              # sinusoids per axis
T_MIN, T_MAX = 6.0, 15.0                # periods [s], typical offshore
SEED = 42

# ---------------- lidar ----------------
LIDAR_PATH = "/World/Rig/LidarMount/RPLIDAR_S2E"
LIDAR_POS  = (2.15, 2.85, 0.125)        # relative to well center
LIDAR_ROT  = (0.0, 0.0, -135.0)         # yaw so +x of the lidar points at the well center
SCAN_HZ    = 10.0
FOV_DEG    = 110.0                      # simulated field of view [deg], centered on the lidar's +x

# ---------------- robot arm (see robots/<name>.yaml for the robot itself) ----------------
ROBOT    = "KR210"
ARM_POS  = (0.0, 3.5, 0.25)             # base relative to well center [m]
ARM_ROT  = (0, 0, -90)                  # roll, pitch, yaw [deg]

# ---------------- tool camera ----------------
ARM_MODE     = "watch"             # home | test | track | watch
LEAD_SEC     = 0.0                 # [s] track: aim this far ahead on the predicted path; 0 = current estimate
WATCH_POS    = (0.0, 2.2, 1.2)     # [m] watch: where the tool is held
WATCH_LOOK   = (0.0, 0.0, 0.125)   # [m] watch: what the camera points at
TOOL_Z       = 1.5                      # tool height above deck [m]
STANDOFF     = 0.5                      # distance from riser surface to tool [m]
TOOL_AIM     = (0.0, -1.0, 0.0)         # track: tool axis direction in world (base at +y -> aim at the riser)
IK_W_ROT     = 1.0
IK_K_POSTURE = 0.05                     # nullspace pull toward home per frame
IK_LAMBDA    = 0.05                     # damping for the least-squares IK



# ---------------- tracking ----------------
TRAIL_SEC = 5.0                         # history shown [s]
PRED_SEC  = 1.0                         # prediction horizon [s]
GATE_R    = 1.0                         # accept candidates within this radius of the prediction [m]


# ---------------- visualization ----------------
MAX_RANGE = 30.0
N_BEAMS   = 720
NEAR, FAR = 0.5, 10.0                   # beam color: red at NEAR, green at FAR
WHITE     = (1.0, 1.0, 1.0, 0.35)
FPS_GUESS = 60.0
LIDAR_ROTATING_VIEW = False             # True: show rotating sweep, False: accumulated full scan
DBG = True

# ---------------- tool camera ----------------
CAM_ENABLE   = True
CAM_OFFSET   = (0.0, 0.0, 0.10)    # [m] housing position in the tool frame
CAM_ROT      = (0.0, 0.0, 0.0)     # [deg] housing rotation in the tool frame
CAM_RES      = (640, 480)
CAM_HZ       = 20
CAM_HFOV_DEG = 70.0                # horizontal field of view
CAM_WINDOW   = True

# ---------------- ROS 2 ----------------
# publishes /lidar/points, /tf, /clock, camera and ground truth; run ros2/riser_estimator_node.py
ROS2_ENABLE     = True
ROS_WORLD_FRAME = "well_center"
ROS_LIDAR_FRAME = "lidar"
ROS_CAM_FRAME   = "tool_camera_optical"
ROS_LIDAR_TOPIC = "/lidar/points"
ROS_CAM_TOPIC   = "/tool_camera"
