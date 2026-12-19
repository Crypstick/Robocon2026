"""Every number the simulator uses, in one place. Units: metres, kg, seconds, radians unless the name says otherwise.

Robot frame: x forward, y left, z up. World frame: x east, y north (right / up on the field drawing), z up; the field floor is
z = 0 and the field is centred on the origin.
"""
import math

# --- connection (the controller script connects here when ROBOCON_SIM=1) ---
HOST = "127.0.0.1"
PORT = 5760
# --- sim/host.py: the host's own controller script uses PORT; the copies it runs for phone players get their own ---
LAN_PORT = 8080             # phones open http://<host's address>:LAN_PORT
LAN_RATE = 60               # times a second the host runs the field and redraws its window
SCRIPT_PORT_FIRST = 5761    # phone players' script copies connect on SCRIPT_PORT_FIRST + team's place in TEAMS
PAD_PORT_FIRST = 5771       # ... and get their phone's pad on PAD_PORT_FIRST + team's place in TEAMS (UDP)
PAD_RELEASED_AFTER = 0.5    # s without a word from a phone: its robot's inputs count as let go
LAN_PLAYER_LOST_AFTER = 60.0 # s a phone can be gone before its team is free again and its script copy stops
CONTROLLER_SCRIPT = "src/esp32_controller_armSeqTest.py"   # from the repo folder: what the host runs for everyone

# --- timing ---
PHYSICS_DT = 0.002          # MuJoCo step
SLAVE_PERIOD = 0.005        # robot_slave loop() rate in the sim (200 Hz)
TELEM_PERIOD = 0.05         # sendTelemetry(): 20 Hz, like the firmware
CONTROLLER_LOST_AFTER = 1.0 # robot_slave stops driving after this long without a packet

# --- field (General Division Appendix 1, 31th_field_high_english.pdf) ---
# World x = right on the drawing, y = up on the drawing, origin at the centre, so the top camera shows the drawing.
FIELD = 5.4                 # 5400 x 5400 outer edge to outer edge, bins and slopes included
EDGE = 0.4                  # perimeter band: the bin row in the middle of each side, slopes either side of it
SLOPE_H = 0.20              # the hatched slopes rise from the floor to 200 mm at the outer edge over the 400 band
FIELD_RAISE = 0.30          # the field sits 300 mm above the venue floor
OPERATOR_BAND = 1.0         # operator area width outside the field
START_AREA = 0.6            # 600 x 600, 400 in from both edges, one per corner
SCATTER = 1.2               # centre waste scattering area
DROP_FRAME = 1.0            # items are dropped inside a 1000 x 1000 frame (2-1-3)
BIN_W, BIN_D, BIN_H = 0.250, 0.380, 0.204   # DAISO folding container: 250 along the edge, 380 deep, 204 tall
BIN_GAP = 0.320             # between bins and beside them: closed off, category colour
STEP_H = 0.012              # sorting area plates are a 12 mm step
AREA_DEPTH = 0.6            # sorting area plate: 600 deep, starting 400 in from the edge
AREA_LEN = {"north": 2.7, "south": 2.7, "east": 2.6, "west": 2.6}

CATEGORIES = ["combustible", "plastic", "battery", "recyclable"]
SIDE_OF_CATEGORY = {"combustible": "north", "plastic": "east", "battery": "south", "recyclable": "west"}
CATEGORY_RGBA = {"combustible": (0.57, 0.82, 0.31, 1), "plastic": (1.0, 0.6, 1.0, 1),
                 "battery": (0.0, 0.44, 0.75, 1), "recyclable": (0.71, 0.78, 0.91, 1)}
# team = start area number on the drawing: 1 green (top left), 2 blue (top right), 3 red (bottom right), 4 yellow
TEAMS = ["green", "blue", "red", "yellow"]
TEAM_CORNER = {"green": "northwest", "blue": "northeast", "red": "southeast", "yellow": "southwest"}
MY_TEAM = "blue"
OPERATOR_EDGE = "north"     # which edge of your corner you stand at (your operator area runs along both)
# bin order along each side as drawn: left to right on the top and bottom, top to bottom on the left and right
BIN_ORDER = {
    "north": ["green", "blue", "red", "yellow"],   # 1 2 3 4
    "south": ["blue", "green", "yellow", "red"],   # 2 1 4 3
    "west":  ["red", "blue", "green", "yellow"],   # 3 2 1 4
    "east":  ["blue", "red", "yellow", "green"],   # 2 3 4 1
}
TEAM_RGBA = {"red": (0.85, 0.2, 0.2, 1), "blue": (0.2, 0.4, 0.9, 1), "yellow": (0.95, 0.8, 0.15, 1),
             "green": (0.2, 0.7, 0.3, 1)}
# start area / operator area paint, as on the drawing
TEAM_AREA_RGBA = {"green": (0.77, 0.88, 0.71, 1), "blue": (0.74, 0.84, 0.93, 1), "red": (1.0, 0.0, 0.0, 1),
                  "yellow": (1.0, 1.0, 0.0, 1)}
SCATTER_RGBA = (0.75, 0.56, 0.0, 1)

# --- match (rulebook 4) ---
MATCH_TIME = 120.0          # 120 = qualifying / repechage, 180 = final
COUNTDOWN = 3.0             # "3, 2, 1, whistle"
SETTLE_TIME = 0.8           # items fall and settle before the countdown starts
FALSE_START_PENALTY = 5
CORRECT_POINTS = 1
WRONG_PENALTY = 2
BATTERY_WRONG_PENALTY = 5
UNSEPARATED_PENALTY = 2
DUMPING_PENALTY = 10        # once per match, however many items leave the field
RESULTS_CSV = "results.csv" # in sim/, one row per match

LAN_RESULTS_CSV = "results_lan.csv"   # the same for LAN matches, one row per team
BUMP_SPEED = 1.0            # m/s: two robots hitting each other faster than this tells both players

# --- robot body ---
ROBOT_MASS = 15.0
CHASSIS = (0.46, 0.46)      # footprint (the CAD is 509 mm square including motor ends)
CHASSIS_Z = (0.02, 0.07)    # bottom / top of the chassis box (Robot V2: polycarbonate plate 66-69 mm up)
WHEEL_DIAMETER = 0.1016     # 4" omni, direct drive (motor turns/s = wheel turns/s)
WHEEL_RADIUS_FROM_CENTRE = 0.21   # distance from robot centre to each wheel's contact, for rotation speed
WHEEL_RAMP = 15.0           # turns/s^2 the wheels may change speed by: 0 -> 1.6 m/s in ~0.26 s, stops in ~26 cm.
                            # The ODrive config in the README has vel_ramp_rate 10 (0.36 s, 36 cm); 60 felt game-like
WHEEL_SPEED_MAX = 8.0       # turns/s a wheel can be told to do: MAX_TRANS_SPEED 5 + MAX_ROT_SPEED 3 in the controller
                            # script, so nobody's script makes their robot faster
TRACTION_MU = 0.8           # caps the drive force at mu * m * g
DRIVE_TAU = 0.05            # how fast the chassis follows the wheels (s)

# --- arm (servo steps: 4096 per turn). From Robot V2 in Fusion: turntable at the chassis centre, uncapper funnel
# 140 mm to its right (top 268 mm up), storage tray 146 mm behind it (rim 148 mm up), 90 deg apart around it.
# HOME faces straight ahead, TO_UNCAPPER (2911 shoulder steps on) faces the uncapper on the right (the elbow servo
# was re-zeroed reversed: fewer steps lifts the boom). The link lengths, gearing and angles aren't in the CAD: they were
# fitted (18 Dec, to the controller script's poses then; 19 Dec: elbow ratio and shoulder refitted to the
# poses copied from arm_control.py) so HOME is on the floor past the bumper with the jaws down,
# TO_UNCAPPER_2 is over the funnel, TO_BASKET down over the tray (boom over the top, shoulder unchanged), all within
# ~1 cm of where the first fit had them. Change a pose a lot in the script and these drift: refit them. ---
STEP = 2 * math.pi / 4096
SERVO_IDS = {"gripper": 10, "elbow": 20, "shoulder": 9, "wrist_rotate": 11, "wrist_down": 6, "uncapper": 22}   # ARM_IDS
HOME_STEPS = {"gripper": 1250, "elbow": 3170, "shoulder": 1000, "wrist_rotate": 3300, "wrist_down": 1625, "uncapper": 0}
# (HOME in src/esp32_controller_armSeqTest.py: the arm starts here)
ARM_BASE = (0.0, 0.0, 0.098)   # top of the turntable bearing, robot frame
PIVOT_UP = 0.03                # boom pivot above the turntable
PIVOT_FORWARD = 0.025          # boom pivot ahead of the turntable axis (turns with it)
BOOM_LEN = 0.275
WRIST_LEN = 0.128              # wrist pivot to where the gripper hand is mounted
HAND_LEN = 0.055               # hand mount to the centre between the jaws
HAND_PITCH = math.radians(-129.8)   # jaws' direction relative to the wrist link: (nearly) straight down at HOME,
                                    # so a flat wooden block can be gripped from above
SHOULDER_HOME_ANGLE = 0.0      # turntable yaw at HOME (0 = straight ahead, + = left): HOME faces forward
SHOULDER_RATIO = -0.352        # turntable yaw per servo step (x STEP), minus = more steps turns it clockwise:
                               # HOME -> TO_UNCAPPER (2911 steps) turns it 90 deg, to the uncapper on the right
ELBOW_RATIO = -1.090           # boom pitch per step, plus = up (fewer steps lifts it: HOME 3170 -> LIFT 2158)
WRIST_RATIO = -1.057
ELBOW_HOME_ANGLE = math.radians(-21.4)   # boom pitch at HOME (from horizontal)
WRIST_HOME_ANGLE = math.radians(69.6)    # wrist relative to the boom at HOME
SERVO_MAX_SPEED = 3400         # steps/s (library clamp); a speed of 0 means this

# --- gripper (matches the GRIP_* values in the controller script) ---
GRIP_OPEN_STEPS = 1038
GRIP_CLOSED_STEPS = 2990        # jaws meet here (GRIP_CLOSED in the controller script)
GRIP_MAX_WIDTH = 0.120         # jaw gap at GRIP_OPEN_STEPS
# jaw gap (m) at gripper positions, straight lines between: the linkage closes slowly near the end. Anchored on
# the robot: a 65 mm bottle first gripped at 2614 (18 Dec recording), inside BOTTLE_GRIP and before SLIM_BLOCK_POS
# 2840; a 21 mm slim block (2890 is a guess) past it and before GRIP_CLOSED - GRIP_EMPTY_MARGIN (2940); the jaws
# meet at 2990.
GRIP_GAP_TABLE = [(1038, 0.120), (2614, 0.065), (2890, 0.021), (2990, 0.0)]
GRIP_REACH = 0.035             # an item counts as between the jaws within this of its surface
GRIP_REACH_DOWN = 0.09         # ... and with its centre up to this far under the jaw centre (low items like a battery)
GRIP_HELD_LOAD = 1000          # load reported while squeezing something (the robot reads 1000; the script wants >= GRIP_LOAD)
GRIP_FREE_LOAD = 30

# --- uncapper (servo 22) and basket. Their positions are computed at startup from the TO_UNCAPPER_2 / TO_BASKET poses
# below, so those macros line up with them. ---
UNCAP_POSE = {"elbow": 2200, "shoulder": 3911, "wrist_down": 1865, "wrist_rotate": 3300}   # TO_UNCAPPER_2 (shoulder: TO_UNCAPPER)
BASKET_POSE = {"elbow": 1680, "shoulder": 1000, "wrist_down": 3933}   # TO_BASKET (PICK_BASKET): shoulder stays, the boom swings over
FUNNEL_TOLERANCE = 0.08        # gripper within this (horizontally) of the funnel axis counts as lined up
UNCAP_TURNS = 1.5              # servo 22 turns needed to clamp + unscrew
UNCAP_AUTO_DWELL = None        # s holding a capped bottle lined up that also uncaps it (for a script whose macros
                               # don't turn servo 22). None = only servo 22 turning UNCAP_TURNS uncaps (UNSCREW_CAP)
BASKET_SIZE = (0.14, 0.14, 0.075)   # Robot V2 storage tray: 141 x 142 mm, rim 148 mm up
BASKET_TOLERANCE = 0.12        # releasing / gripping with the jaws this close (horizontally) to the basket uses it
BASKET_REACH_ABOVE = 0.35      # ... and no higher than this above its rim (TO_BASKET stops ~0.1 m above it)
BASKET_GRID = 2                # slots per side in each layer; GRIP takes the item in the slot nearest the jaws

# --- items (rulebook 2-3). size: box (x, y, z) or cylinder (radius, half-height). grip: jaw gap when holding it. ---
ITEMS = {
    "bottle_500": dict(category="recyclable", count=10, shape="cylinder", size=(0.0325, 0.095), mass=0.025,
                       rgba=(0.75, 0.9, 1.0, 0.55), grip=0.065, capped=True),
    "bottle_2000": dict(category="recyclable", count=10, shape="cylinder", size=(0.053, 0.155), mass=0.045,
                        rgba=(0.7, 0.88, 1.0, 0.5), grip=0.105),
    "cup": dict(category="combustible", count=10, shape="cylinder", size=(0.045, 0.048), mass=0.012,
                rgba=(0.95, 0.95, 0.9, 1), grip=0.088, lidded=True),
    "block": dict(category="combustible", count=10, shape="box", size=(0.1125, 0.0105, 0.005), mass=0.025,
                  rgba=(0.8, 0.62, 0.4, 1), grip=0.021),   # gripped from above, across its 21 mm width
    "sd_case": dict(category="battery", count=10, shape="box", size=(0.035, 0.028, 0.007), mass=0.04,
                    rgba=(0.25, 0.25, 0.3, 1), grip=0.056, sticker=True),   # lying flat, gripped from above across its 56 mm side
    "battery_adapter": dict(category="battery", count=10, shape="cylinder", size=(0.013, 0.025), mass=0.03,
                            rgba=(0.2, 0.5, 0.25, 1), grip=0.026, sticker=True),
    "cap": dict(category="plastic", count=10, shape="cylinder", size=(0.015, 0.009), mass=0.002,
                rgba=(0.95, 0.4, 0.1, 1), grip=0.030, pooled=True),   # appear when a bottle is uncapped
}
CAP_RGBA = (0.95, 0.4, 0.1, 1)
LID_RGBA = (0.9, 0.9, 0.95, 0.9)
STICKER_RGBA = (1.0, 0.85, 0.0, 1)
ITEM_FRICTION = 0.8

# --- cameras ---
OPERATOR_FOVY = 42             # operator camera field of view (deg): smaller = zoomed in
OPERATOR_LEAD = 0.25           # the operator view aims this fraction of the way from the robot to the field centre
EYE_HEIGHT = 1.6               # operator's eyes above the venue floor

SHOW_HUD = True            # text panels at start (F8 toggles; the countdown and messages always show)
SHOW_FIELD_LABELS = True   # text on the field at start (F7 toggles)
