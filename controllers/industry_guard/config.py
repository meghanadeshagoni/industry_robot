# Settings for Industry Guard AI. All distances are in metres.

import math
import os

# --- Driving ---
MAX_SPEED = 6.28                # top wheel speed of the e-puck (rad/s)
CRUISE_SPEED = 5.0              # normal driving speed (rad/s)
TURN_GAIN = 4.0                 # how strongly the robot steers toward the next waypoint
ACCEL = 0.35                    # max change in wheel speed per step (smooth starts/stops)
WAYPOINT_TOL = 0.08             # distance (m) that counts as reaching a waypoint
GOAL_TOL = 0.03                 # tighter distance (m) for the final stop at a station

# --- Map and path planning ---
ARENA_HALF = 2.0                # half the factory floor width (m); floor is 4 m x 4 m
GRID_RES = 0.05                 # size of one map cell (m)
INFLATE = 0.12                  # safety margin (m) added around every obstacle on the map

# --- Obstacle detection (proximity sensors) ---
FRONT_THRESHOLD = 120           # proximity-sensor value that means something is in front
OBSTACLE_AHEAD = 0.17           # distance (m) ahead where a detected obstacle is placed on the map
OBSTACLE_RADIUS = 0.20          # radius (m) of the blocked zone marked for a detected obstacle
SENSOR_BEARING = {0: -0.30, 1: -0.80, 6: 0.80, 7: 0.30}  # angle (rad) of each front proximity sensor

# --- Vision: camera checks and red warning panel ---
MIN_BRIGHTNESS = 15             # image darker than this = camera fault
MAX_BRIGHTNESS = 240            # image brighter than this = camera fault
MIN_CONTRAST = 2.0              # image flatter than this = camera fault
RED_HSV_RANGES = [((0, 120, 70), (10, 255, 255)),  # HSV ranges for red (red wraps around hue 0/180)
                  ((170, 120, 70), (180, 255, 255))]
MIN_PANEL_AREA = 0.005          # smallest red area (fraction of image) that can be a panel
MIN_RECTANGULARITY = 0.70       # how box-shaped a red blob must be to count as a panel
MIN_PANEL_ASPECT = 1.2          # min width/height ratio of a warning panel
UNCERTAIN_RED = 0.003           # red fraction above this, but not a clear panel = uncertain

# --- Sensors and anomaly detection ---
SAMPLES_PER_VISIT = 5           # sensor readings taken at each station
MIN_VALID_SAMPLES = 3           # fewer valid readings than this = sensor fault
TEMP_RANGE = (-20.0, 150.0)     # physically possible temperature range (deg C)
VIB_RANGE = (0.0, 50.0)         # physically possible vibration range (mm/s)
IFOREST_TREES = 200             # number of trees in the Isolation Forest
IFOREST_CONTAMINATION = 0.01    # expected share of outliers in the healthy training data

# --- On-screen display ---
HUD_EVERY = 6                   # redraw the on-screen display every N steps
MAP_PX = 240                    # size of the HUD map in pixels

# --- Run settings (can be changed in the robot's customData) ---
DEFAULT_SETTINGS = {"mode": "patrol", "interval": 60.0, "rounds": 0, "runs": 12,
                    "autostart": True}
MIN_INTERVAL = 5.0              # shortest allowed wait between patrol rounds (s)

# --- Inspection stations: position, size, where to stop, normal readings ---
STATIONS = [
    {"id": "S1", "equipment": "Electric Motor", "node": "S1_MOTOR",
     "pos": (-1.20, 1.65), "size": (0.30, 0.20), "inspect": (-1.20, 1.35),
     "temp_nominal": 55.0, "vib_nominal": 2.0},
    {"id": "S2", "equipment": "Water Pump", "node": "S2_PUMP",
     "pos": (0.00, 1.65), "size": (0.30, 0.20), "inspect": (0.00, 1.35),
     "temp_nominal": 52.0, "vib_nominal": 2.3},
    {"id": "S3", "equipment": "Air Compressor", "node": "S3_COMPRESSOR",
     "pos": (1.20, 1.65), "size": (0.30, 0.20), "inspect": (1.20, 1.35),
     "temp_nominal": 58.0, "vib_nominal": 2.1},
    {"id": "S4", "equipment": "Transformer", "node": "S4_TRANSFORMER",
     "pos": (1.65, 0.20), "size": (0.20, 0.30), "inspect": (1.35, 0.20),
     "temp_nominal": 60.0, "vib_nominal": 1.6},
    {"id": "S5", "equipment": "Diesel Generator", "node": "S5_GENERATOR",
     "pos": (1.65, -1.00), "size": (0.20, 0.30), "inspect": (1.35, -1.00),
     "temp_nominal": 54.0, "vib_nominal": 2.6},
    {"id": "S6", "equipment": "Control Panel", "node": "S6_CONTROL_PANEL",
     "pos": (0.30, -1.65), "size": (0.30, 0.20), "inspect": (0.30, -1.35),
     "temp_nominal": 45.0, "vib_nominal": 0.8},
]
STATION_BY_ID = {s["id"]: s for s in STATIONS}  # quick lookup: station id -> station data
HOME = (-1.50, -1.50)           # docking position (x, y) in metres
HOME_HEADING = 0.785            # starting heading at home (rad)
DOCK_HEADING = math.pi          # heading the robot turns to when it docks (rad)

# --- Fixed objects on the map: (x, y, size_x, size_y) ---
FIXTURES = [
    (-0.10, 0.55, 1.60, 0.12),   # conveyor belt
    (-1.65, 0.30, 0.15, 0.90),   # storage rack A
    (0.60, -0.50, 0.30, 0.30),   # pallet stack A
    (-0.60, -0.90, 0.30, 0.30),  # pallet stack B
    (-1.78, -1.50, 0.06, 0.12),  # charger
    (1.92, 1.92, 0.08, 0.08),    # pillar NE
    (-1.92, 1.92, 0.08, 0.08),   # pillar NW
    (1.92, -1.92, 0.08, 0.08),   # pillar SE
    (-1.92, -1.92, 0.08, 0.08),  # pillar SW
]
# everything on the known map: stations + fixtures
KNOWN_OBSTACLES = [(s["pos"][0], s["pos"][1], *s["size"]) for s in STATIONS] + FIXTURES

# --- Test-mode obstacles and factory animation ---
# obstacles that are NOT on the map: (node name, radius in m)
UNMAPPED = [("UNMAPPED_1", 0.09), ("UNMAPPED_2", 0.15), ("UNMAPPED_3", 0.07)]
PANEL_Z_SHOWN, PANEL_Z_HIDDEN = 0.06, -0.5  # height of a warning panel when shown / hidden
OBST_CLEAR_TARGET = 0.45        # random obstacles stay this far (m) from stations and home
OBST_CLEAR_ROBOT = 0.40         # random obstacles stay this far (m) from the robot start
OBST_CLEAR_EACH = 0.45          # random obstacles stay this far (m) from each other
OBST_ON_ROUTE = 0.7             # chance that a random obstacle is placed on the planned route
PARK_POS = [(2.35, 1.2), (2.35, 1.5), (2.35, 1.8)]  # off-floor spots where unused obstacles are parked
BELT_START, BELT_LENGTH, BELT_SPEED = -0.82, 1.44, 0.08  # conveyor belt animation: start x, length, speed
BELT_Y, BELT_Z = 0.55, 0.152    # conveyor belt position: y and height
FAN_SPEED = 12.0                # spin speed of the animated fan (rad/s)

# --- The 12 test-mode runs ---
TEST_SCENARIOS = [
    ("baseline", {}),   # fixed layout, no faults
    ("random", {}), ("random", {}), ("random", {}), ("random", {}),
    ("random", {}), ("random", {}), ("random", {}), ("random", {}),
    ("blocked_station", {"blocked": "S5"}),   # S5 unreachable
    ("camera_fault", {"camera": "S1"}),   # camera fails at S1
    ("sensor_fault", {"sensor": "S6"}),   # sensor fails at S6
]

# --- Station status names and their colours ---
STATUSES = ("Normal", "Check Required", "High Priority", "Not Inspected")
STATUS_HEX = {"Pending": 0x6B7785, "Scanning": 0x1E90FF, "Normal": 0x22DD55,
              "Check Required": 0xFFA500, "High Priority": 0xFF2222, "Not Inspected": 0x9B59B6}
STATUS_BGR = {"Pending": (133, 119, 107), "Scanning": (255, 144, 30), "Normal": (85, 221, 34),
              "Check Required": (0, 165, 255), "High Priority": (34, 34, 255),
              "Not Inspected": (182, 89, 155)}
STATUS_RGB = {"Pending": (0.35, 0.35, 0.35), "Scanning": (0.1, 0.55, 1.0),
              "Normal": (0.1, 0.9, 0.25), "Check Required": (1.0, 0.65, 0.0),
              "High Priority": (1.0, 0.05, 0.05), "Not Inspected": (0.6, 0.35, 0.7)}
SHORT = {"Pending": "WAITING", "Scanning": "SCANNING", "Normal": "NORMAL",
         "Check Required": "CHECK", "High Priority": "HIGH", "Not Inspected": "N/A"}

# --- File and folder paths ---
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(BASE_DIR, "data")
BASELINE_CSV = os.path.join(DATA_DIR, "healthy_baseline.csv")
OUT_DIR = os.path.join(BASE_DIR, "output")
IMG_ROOT = os.path.join(OUT_DIR, "inspection_images")
MAP_DIR = os.path.join(OUT_DIR, "maps")
CSV_PATH = os.path.join(OUT_DIR, "inspection_log.csv")
SUMMARY_PATH = os.path.join(OUT_DIR, "mission_summary.txt")
TEST_CSV_PATH = os.path.join(OUT_DIR, "test_results.csv")
TEST_STATION_CSV_PATH = os.path.join(OUT_DIR, "test_station_results.csv")
TEST_SUMMARY_PATH = os.path.join(OUT_DIR, "test_summary.txt")


def parse_settings(text):
    """Read 'key=value; key=value' from the robot's customData. Bad values keep the default."""
    cfg = dict(DEFAULT_SETTINGS)
    for part in (text or "").replace(",", ";").split(";"):
        if "=" not in part:
            continue
        key, value = [t.strip().lower() for t in part.split("=", 1)]
        try:
            if key == "mode" and value in ("single", "patrol", "test"):
                cfg["mode"] = value
            elif key == "interval":
                cfg["interval"] = max(MIN_INTERVAL, float(value))
            elif key == "rounds":
                cfg["rounds"] = max(0, int(value))
            elif key == "runs":
                cfg["runs"] = max(1, int(value))
            elif key == "autostart":
                cfg["autostart"] = value in ("1", "yes", "true", "on")
        except ValueError:
            print(f"[SETTINGS] Ignoring bad value '{part.strip()}'")
    return cfg
