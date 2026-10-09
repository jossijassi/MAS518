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
TRANSLUCENT = True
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

ARM_MODE     = "track"                  # "home" | "test" | "track"
TOOL_Z       = 1.5                      # tool height above deck [m]
STANDOFF     = 0.5                      # distance from riser surface to tool [m]
USE_PRED     = True                     # follow the prediction instead of the current estimate
TOOL_AIM     = (0.0, 0.0, 1.0)          # world direction the tool axis should point
IK_LAMBDA    = 0.05                     # damping for the least-squares IK
IK_W_ROT     = 0.3                      # orientation weight relative to position
IK_K_POSTURE = 0.05                     # nullspace pull toward home per frame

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
DBG = False
