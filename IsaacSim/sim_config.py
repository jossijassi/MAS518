"""All tunable constants for the riser-tracking simulation.

World origin = well center at deck level, Z up. All positions are offsets from it, in meters,
all angles in degrees. Sections follow the scene: files -> platform -> riser -> clamps ->
sensors -> estimator -> arm -> output."""

# ============================================================================ model files
MODEL_DIR = "/home/pc/MAS518/CAD"
RISER_STL = f"{MODEL_DIR}/Riser/Riser.stl"
WELL_STL  = f"{MODEL_DIR}/WellCenter/WellCenter.stl"
SHELF_STL = f"{MODEL_DIR}/Shelf/Shelf.stl"
CLAMP_STL = f"{MODEL_DIR}/Clamp/Clamp_assembly_are.STL"
STL_SCALE = 1.0                         # 1.0 if the STL files are in meters
CLAMP_SCALE = 0.001

# ============================================================================ platform layout
WELL_Z0   = 0.0                         # well center STL origin compensation

ARM_POS   = (0.0, 3.5, 0.25)
ARM_ROT   = (0, 0, -90)                 # roll, pitch, yaw

# ---------------- ROS 2 ----------------
ARM_SOURCE = "none"    # "ros": joint angles from ROS 2 | "fixed": TOOLTIP_TARGET via IK | "riser": follow the riser via IK | "none": stay home
ROS_ENABLE = True
ROS_JOINT_COMMAND_TOPIC = "/{robot}/joint_command"  # {robot} = name from the robot YAML
ROS_JOINT_STATE_TOPIC   = "/{robot}/joint_states"
ROS_SCAN_TOPIC      = "/scan"           # sensor_msgs/LaserScan, like the real RPLIDAR driver
ROS_SCAN_RANGE_MIN  = 0.05              # [m] RPLIDAR S2E minimum range
ROS_RISER_TOPIC     = "/riser/position" # geometry_msgs/PointStamped from the tracker node (world frame)
ROS_WORLD_FRAME     = "world"
ROS_LIDAR_FRAME     = "lidar"

# ---------------- arm: where the tooltip should be ----------------
TOOLTIP_TARGET = (0.0, 1.5, 1.5)  # [m] world, used when TOOLTIP_SOURCE == "fixed"
TOOL_Z   = 1.5                  # [m] tooltip height when following the riser
STANDOFF = 0.5                  # [m] gap between riser surface and tooltip, on the arm's side

LIDAR_POS = (2.15, 2.85, 0.125)
LIDAR_ROT = (0.0, 0.0, -135.0)          # yaw so the lidar's +x points at the well center

SHELF_POS = (2.75, 3.75, 0.25)
SHELF_ROT = (0, 0, 90)

CLAMP_ROW_HEIGHTS = [0.125, 0.52, 0.915, 1.32]
CLAMPS_PER_ROW    = 6
CLAMP_SPACING     = 0.5
CLAMP_ROW_X0      = -1.25
CLAMP_SLOTS = [(CLAMP_ROW_X0 + column * CLAMP_SPACING, 0.0, row_height)
               for row_height in CLAMP_ROW_HEIGHTS
               for column in range(CLAMPS_PER_ROW)]

# ============================================================================ riser
# geometry of the stack
RISER_PART_H   = 12.60                  # part length / stack pitch [m]
RISER_Z0       = -0.75                  # z of part 0 relative to deck (STL origin compensation)
RISER_PART_ROT = (0, 0, 90)             # per-part rotation to get the STL upright
RISER_RADIUS   = 1.5494 / 2.0           # pipe radius [m]; None = estimate from bounding box
N_RISER_START  = 4                      # parts in the stack at start
N_RISER_MAX    = 10                     # parts are added on top while lowering, up to this
N_RISER_AHEAD  = 3                      # keep this many parts above the one being clamped

# appearance
TRANSLUCENT = False                     # True: hide the stack, keep a thin band at lidar height for the sensor
BAND_HEIGHT = 0.1                       # [m]
BAND_WALL   = 0.02                      # [m]

# motion ("nature"): xy drift = sum of sinusoids, heave = sum of sinusoids in z
R_MAX  = 1.0                            # max radial offset from well center [m]
N_COMP = 3                              # sinusoids per axis
T_MIN, T_MAX = 6.0, 15.0                # periods [s]
SEED   = 42
HEAVE_AMP = 0.3                         # max vertical offset [m], always on - also while clamping
HEAVE_T_MIN, HEAVE_T_MAX = 8.0, 14.0    # periods [s]

# lowering sequence: go to a clamp point -> wait for the clamp -> next point ...
CLAMP_POINT_INSET      = 2.0            # clamp points this far from each end of a part [m]
CLAMP_POINT_ABOVE_BASE = 1.0            # a clamp point stops this far above the arm base [m]
LOWER_SPEED    = 0.3                    # [m/s]
LOWER_ACCEL    = 0.2                    # [m/s^2]
WAIT_FOR_ARM   = True                   # True: stay until the arm reports the clamp attached
CLAMP_WAIT_SEC = 8.0                    # dwell at each point when WAIT_FOR_ARM is False [s]

# ============================================================================ clamps on the shelf
CLAMP_MASS  = 5.0                      # [kg]
CLAMP_ROT   = (-90, 0, 180)                 # how a clamp lies in its slot


# ============================================================================ sensors
# lidar
LIDAR_PATH = "/World/Rig/LidarMount/RPLIDAR_S2E"
SCAN_HZ    = 10.0
FOV_DEG    = 110.0                      # simulated field of view, centered on the lidar's +x

# tool camera (mounted on the tool link; its view direction defines the arm's tool axis)
CAM_ENABLE   = True
CAM_OFFSET   = (0.0, 0.0, 0.10)         # housing position in the tool frame [m]
CAM_ROT      = (0.0, 90.0, 0.0)         # housing rotation in the tool frame; (0,90,0) looks along tool0 -z
CAM_RES      = (640, 480)
CAM_HZ       = 20
CAM_HFOV_DEG = 70.0                     # horizontal field of view
CAM_WINDOW   = True                     # open a second viewport showing the camera
CAM_FORWARD_IN_CAMERA = (0, 0, -1)      # axis of the camera prim the image looks along (USD default -z)
CAM_UP_IN_CAMERA      = (0, 1, 0)       # axis that is the top of the image (USD default +y)

# ============================================================================ estimator (tracker)
TRAIL_SEC        = 5.0                  # history shown [s]
PRED_SEC         = 1.0                  # prediction horizon [s]
GATE_R           = 1.0                  # accept candidates within this radius of the prediction [m]
TRACK_STABLE_SEC = 3.0                  # tracker must be locked this long before the arm acts on it [s]

# ============================================================================ arm
ROBOT    = "KR210"                      # robot folder under ROBOT_DIR (robots.py), matched by prefix
ARM_MODE = "mission"                      # home | test | watch | track | clamp

# tool
TCP_OFFSET = 0.12                       # tool center point: this far along the tool axis from the tool link
                                        # origin (clamp contact point / camera lens) [m]; YAML task.tcp_offset overrides
# motion limits and IK
MAX_JOINT_ACC_DEG  = 200.0              # joint command acceleration limit [deg/s^2]
LEAD_SEC           = 0.2                # act on the riser position this far ahead (compensates arm lag) [s]
IK_MAX_ITER        = 30                 # iterations per frame
IK_DAMPING         = 0.02               # damped least squares factor
IK_USE_BEST_EFFORT = True               # True: move toward the closest reachable pose when the target is out of reach

# poses per mode (TCP positions and look-at points)
STANDBY_POS  = (2.0, 2.0, 2.5)          # where the arm waits: start, riser lowering, tracking lost
STANDBY_LOOK = (0.0, 0.0, 1.25)
WATCH_POS    = (0.0, 2.2, 1.2)
WATCH_LOOK   = (0.0, 0.0, 0.125)
TOOL_Z       = 1.5                      # track: TCP height above deck [m]
TOOL_AIM     = (0.0, 0.0, 1.0)          # track: world direction of the tool axis
STANDOFF     = 0.5                      # track: TCP distance from the riser surface; clamp: approach distance [m]

# mission (ARM_MODE = "mission"): shelf -> riser -> shelf ...
MISSION_MIN_STANDBY_SEC = 2.0           # [s] pause in standby before fetching the next clamp
GOTO_TOL      = 0.02                    # [m] go_to counts as arrived below this position error
GOTO_TOL_DEG  = 3.0                     # [deg] ... and this aim error
GRASP_APPROACH_DIR     = (0.0, 1.0, 0.0)  # world direction the tool approaches a clamp on the shelf from
GRASP_POINT_OFFSET     = (0.0, 0.0, 0.0)  # [m] grasp point relative to the clamp's origin (world axes)
GRASP_PRE_DISTANCE     = 0.40           # [m] pre-grasp point this far before the grasp point
GRASP_CONTACT_DISTANCE = 0.0            # [m] TCP stops this far before the grasp point (0 = at it)

# clamp mode
CLAMP_STANDOFF = 0.05                   # TCP distance from the riser surface when clamping [m]
CLAMP_AIM      = "radial"               # "radial": tool axis into the riser, "fixed": TOOL_AIM
CLAMP_TOL      = 0.03                   # position error that counts as "on" [m]
CLAMP_TOL_DEG  = 5.0                    # aim error that counts as "on" (and allows going in from STANDOFF) [deg]
CLAMP_HOLD_SEC = 2.0                    # on target this long -> clamp attached [s]
CLAMP_COLOR = (0.45, 0.30, 0.15)        # display color, 0..1 (brown)

# ============================================================================ output
# plots
PLOTS_ENABLE = True                     # live plot window + CSV log
PLOTS_CSV    = "/home/pc/MAS518/IsaacSim/logs/run.csv"   # None = no file
XY_PLOT_ENABLE = True       # top-down x/y plot of the riser position
XY_PLOT_RANGE  = 2.0        # [m] half-width of the x/y plot view

# lidar beam drawing
MAX_RANGE = 30.0                        # length of beams that hit nothing [m]
N_BEAMS   = 720
NEAR, FAR = 0.5, 10.0                   # beam color: red at NEAR, green at FAR
WHITE     = (1.0, 1.0, 1.0, 0.35)
FPS_GUESS = 60.0
LIDAR_ROTATING_VIEW = False             # True: show a rotating sweep, False: the accumulated full scan

# console
DBG = True                              # status line once per second

# cameras (both use the same camera STL and sensor settings)
CAM_STL          = f"{MODEL_DIR}/Camera/Camera.stl"
CAM_LENS_OFFSET  = (0.05, 0.0, 0.0)     # lens front in the camera STL's own frame [m]
CAM_SENSOR_ROT   = (0, 0, -90)          # turns the sensor so it looks out of the lens [deg]
CAM_RES          = (640, 480)
CAM_HZ           = 20
CAM_FORWARD_IN_CAMERA = (1, 0, 0)       # axis of the camera prim the image looks along
CAM_UP_IN_CAMERA      = (0, 1, 0)       # axis that is the top of the image

TOOL_CAM_ENABLE = True                  # on the arm; its view direction defines the arm's tool axis
TOOL_CAM_OFFSET = (0.0, 0.2, 0.0)       # housing position in the tool frame [m]
TOOL_CAM_ROT    = (-70.0, 0.0, 0.0)     # housing rotation in the tool frame [deg]
TOOL_CAM_HFOV   = 70.0                  # horizontal field of view [deg]
TOOL_CAM_WINDOW = TOOL_CAM_ENABLE
TOOL_CAM_LINK = "Geometry/Base1/Base2/Arm1/Arm2/Arm3/Arm4/ToolArm/TA_T"   # prim path under the robot root; None = the tool link

RIG_CAM_ENABLE  = False                  # fixed on the platform, sees the whole work area
RIG_CAM_POS     = (4.0, -4.0, 3.0)      # [m] relative to well center
RIG_CAM_ROT     = (0.0, 25.0, 135.0)    # [deg] roll, pitch (down is positive), yaw toward the well center
RIG_CAM_HFOV    = 90.0
RIG_CAM_WINDOW  = RIG_CAM_ENABLE

# what to draw (debug_draw)
SHOW_BEAMS        = False   # lidar rays
SHOW_GHOST        = True    # ghost riser when TRANSLUCENT
SHOW_CLAMP_POINTS = False    # cyan/orange rings at the clamp points
SHOW_STOP_HEIGHT  = False   # the thin orange line at the stop height
SHOW_TRACKER      = False   # blue trail, yellow prediction, estimate / truth markers
SHOW_TOOL         = True    # green tool trail, orange target and pull line


# ---------------- cables ----------------
CABLE_ENABLE           = False
CABLE_DIAMETER         = 0.045            # [m]
CABLE_SPACING          = 0.0625           # [m] center to center between the two cables
CABLE_LENGTH           = 1.5              # [m]
CABLE_SEGMENT_LENGTH   = 0.10             # [m] shorter = smoother but heavier to simulate
CABLE_ANCHOR_POS       = (-1.5, 2.5, 2.0) # [m] world position of the top of the cable pair
CABLE_DIRECTION        = (0.0, 0.0, -1.0) # initial layout from the anchor (straight down)
CABLE_SPACING_AXIS     = (1.0, 0.0, 0.0)  # the cables lie side by side along this axis
CABLE_FIXED_TOP        = True             # top fixed in the world (reel / hang-off); False = free cable
CABLE_MASS_PER_METER   = 3.5              # [kg/m]
CABLE_BENDING_STIFFNESS = 200.0           # EI [N m^2]
CABLE_TORSION_STIFFNESS = 150.0           # GJ [N m^2]
CABLE_BENDING_DAMPING  = 10.0             # [N m s/rad] per joint
CABLE_MIN_BEND_RADIUS  = 0.5              # [m] limits how far each joint can bend
CABLE_SOLVER_ITERATIONS = 32
CABLE_COLORS           = [(0.95, 0.75, 0.10), (0.95, 0.45, 0.10)]   # yellow and orange, easy for the camera