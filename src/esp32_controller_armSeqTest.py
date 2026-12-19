from XInput import *
import serial
import time
import math
import threading
import rerun as rr
import os
import random
from pathlib import Path
from rerun.encodings import Angle, RotationAxisAngle

import odrive_settings   # ODrive spinout thresholds / current limits (src/odrive_settings.py)
import protocol as proto   # binary messages (src/protocol.py, mirrors lib/protocol/protocol.h); needs src/pc_master

stop_event = threading.Event()

# --- Serial config ---
SERIAL_PORT = "COM9"  
BAUD_RATE   = 115200
POLL_RATE   = 0.02    # set to 50 hz rn, just f = 1/number

# --- Simulator: with ROBOCON_SIM=1 set, talk to sim/run.py over TCP instead of SERIAL_PORT (same packets) --- #
SIM = os.environ.get("ROBOCON_SIM") == "1"
SIM_URL = f"socket://127.0.0.1:{os.environ.get('ROBOCON_SIM_PORT', '5760')}"   # sim/host.py gives phone players' copies their own


def open_link():
    if not SIM:
        return serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
    from serial.urlhandler.protocol_socket import Serial as SocketSerial

    class SimLink(SocketSerial):
        @property
        def in_waiting(self):   # pyserial's socket in_waiting only says 0 or 1; read() returns what is there
            return 4096 if super().in_waiting else 0

    return SimLink(SIM_URL, timeout=0)

# --- debug switches (set to True to see them; console printing every tick slows the loop) ---
PRINT_COMMANDS = False     # stick values, angle, rot vel, expected vel, loop time, TransAngle text log
PRINT_TELEMETRY = False    # odrv1-speed each telemetry packet

# --- Rerun Config ---
RRD_PATH = Path(__file__).resolve().parent.parent / "data.rrd"   # every run is also saved here (Robocon2026/data.rrd)
RECORD = os.environ.get("ROBOCON_RECORD") != "0"   # sim/host.py: phone players' copies record nothing and open no viewer
rr.init("Robocon2026", default_enabled=RECORD)
if RECORD:
    rr.spawn(connect=False)   # start the viewer, then stream to it and to the file at the same time
    if RRD_PATH.exists():
        try:
            RRD_PATH.replace(RRD_PATH.with_name("data_prev.rrd"))   # keep the previous run once
        except PermissionError:   # Windows: another copy of this script (or a reader) still has it open
            RRD_PATH = RRD_PATH.with_name(f"data_{time.strftime('%H%M%S')}.rrd")
            print(f"WARNING: data.rrd is still open in another program (another copy of this script still running?): "
                  f"recording to {RRD_PATH.name} instead")
    rr.set_sinks(rr.GrpcSink(), rr.FileSink(str(RRD_PATH)))
    print(f"recording to {RRD_PATH}")
startTime = time.time()

# ==================== DRIVE ==================== #
# --- Robot Variables ---
MAX_TRANS_SPEED = 5
MAX_ROT_SPEED = 3
KP = 0.01
KI = 0.5
KD = 0
ROBOT_RELATIVE_AT_START = False  # False = field-oriented (stick forward = where it faced when the yaw was zeroed). Y toggles
DRIVE_FRONT_OFFSET = -90  # degrees the real robot's front is turned from the arm side (+ = clockwise seen from above). not used in the simulator

# ==================== SERVOS ==================== #
# every pos/speed/acc list follows this order (max ARM_MAX_SERVOS)
GRIPPER_ID = 10
SHOULDER_ID = 9
ELBOW_ID = 20
WRIST_ROTATE_ID = 11 #UPPER LIMIT 3858, LOWER LIMIT ... USE SPEED -800 FOR ONE AND 800 FOR THE OTHER
WRIST_DOWN_ID = 6
UNCAPPER_ID = 22
ARM_IDS = [GRIPPER_ID, ELBOW_ID, SHOULDER_ID, WRIST_ROTATE_ID, WRIST_DOWN_ID, UNCAPPER_ID]
ARM_ACC = 0                  # default acceleration when a pose gives none (0..254)
ARM_SPEED = 1000              # default speed when a pose gives none (steps/s)
ARM_LIMITS = (-30719, 30719) #register map stuff to allow multiturn. Poses are checked against this for servos
# e.g. {WRIST_ROTATE_ID: (0, 4095)} = one turn for the wrist; {ELBOW_ID: (-30719, 30719)} = multi-turn elbow only.
SERVO_LIMITS = {}
ARM_CONFIG_PERIOD = 1.0       # seconds between config resends (a rebooted slave picks it up within this)
ARM_MAX_SERVOS = proto.ARM_MAX   # slave capacity (ARM_MAX in protocol.h)

# --- Start-relative servos: they skip, so their absolute reading can't be trusted. The robot reads them when this
# script starts and counts that as HOME: start the script with the wrist_rotate at WRIST_ROTATE_HOME (a target X
# goes to start + (X - its value here)).
WRIST_ROTATE_HOME = 0      # wrist_rotate poses are steps from where it is at startup (start it in the
                           # ROTATE_GRIPPER_1 orientation: that is 0). The gripper and wrist_down use their own
                           # (absolute) readings.
START_RELATIVE = {sid: home for sid, home in {WRIST_ROTATE_ID: WRIST_ROTATE_HOME}.items()
                  if home is not None}   # servo id -> what its startup position counts as
START_TOKEN = random.randint(1, 65535)   # new every run: the robot re-reads the start positions when it changes

# ==================== GRIPPER ==================== #
# --- Gripper (servo GRIPPER_ID). GRIP closes towards GRIP_CLOSED while the robot reads the gripper's load
# (registers 60-61). Once |load| stays at or above GRIP_LOAD for GRIP_LOAD_TIME with the jaws stopped (they moved
# less than STALL_PROGRESS steps in that time) it keeps pushing towards
# GRIP_CLOSED with its torque limit set to the load it gripped with (the average over that time, capped at
# GRIP_HOLD_MAX): if a bump or the arm moving shakes it open, it pushes back with the same force. The next gripper
# move puts the full torque back. Reaching GRIP_CLOSED means nothing was grabbed. At a high GRIP_SPEED the load is
# also high while the jaws close on nothing, so it can't tell a grip on its own. It is plotted under
# robot/grip/load: GRIP_LOAD must be below the load once the gripper has stopped on an object. --- #
GRIP_OPEN = 1038        # set these two to the gripper's real ends
GRIP_CLOSED = 2990      # fully closed with nothing in it
GRIP_EMPTY_MARGIN = 50  # a grip that stops this close to GRIP_CLOSED closed on nothing (jaws met), not gripped
GRIP_SPEED = 3400
GRIP_LOAD = 900         # |load| that counts as gripping (1..1023)
GRIP_LOAD_TIME = 0.3   # seconds the load must stay high with the jaws stopped
GRIP_HOLD_MAX = 750     # cap on the hold torque, 0..1000. Keep it under 800: above 80 % for 2 s the servo drops
                        # itself to 20 % (its registers 34-36) and lets go
GRIP_TIMEOUT = 5.0      # seconds before it gives up and holds where it is
SLIM_BLOCK_POS = 2900   # gripper stopped past this (towards GRIP_CLOSED) on its last grip = slim wooden block.
SLIM_IGNORED_AFTER = 2      # same button pressed more times in a row than this: if_slim stops believing it's a slim block
                            # (3rd left trigger = to the uncapper anyway). Another button or manual mode resets it

UNCAP_DROP_TRAVEL = 0.60    # where it opens to once seated at TO_UNCAPPER_2: 0 = GRIP_OPEN, 1 = GRIP_CLOSED (same
                            # scale as BOTTLE_GRIP_TRAVEL). The same spot however hard the bottle was squeezed
UNCAP_DROP_SPEED = GRIP_SPEED   # at 800 it didn't move off the bottle in 0.4 s (16 Dec recordings)
UNCAP_DROP_WAIT = 0.5       # extra seconds after it has opened, before the regrip
BOTTLE_GRIP_TRAVEL = (0.72, 0.96)   # the regrip must stop in here (on the bottle) before it unscrews: 0 = GRIP_OPEN,
                                    # 1 = GRIP_CLOSED. Bottle regrips on 16 Dec stopped at 0.78 - 0.84; on 18 Dec a
                                    # bottle squeezed by repeated grips stopped at 0.91 (2796 - 2829)
BOTTLE_GRIP = tuple(sorted(round(GRIP_OPEN + part * (GRIP_CLOSED - GRIP_OPEN)) for part in BOTTLE_GRIP_TRAVEL))
REGRIP_TRIES = 2            # regrip not on the bottle: open, back up to TO_UNCAPPER, down and regrip, this many times

# ==================== STALL WATCH ==================== #
# --- Stall watch: while a servo moves to its goal the robot keeps reading it. If it gets no STALL_PROGRESS steps
# closer for STALL_TIME and its |load| is at or above STALL_LOAD, the robot CUTS ITS TORQUE (it goes limp, and a
# shoulder / elbow drops) until its next pose. Stuck with low load (eg. clamped by its angle limits) is only reported.
# The gripper is not watched while gripping. STALL_TIME = 0 turns the watch off. --- #
STALL_LOAD = 700        # |load| that counts as straining (1..1023, same units as GRIP_LOAD)
STALL_TIME = 0.4        # seconds without progress
STALL_PROGRESS = 30     # steps it must get closer within STALL_TIME

# ==================== UNCAPPER ==================== #
# --- Velocity mode: spin(servo, speed) turns a servo nonstop (steps/s, the sign is the direction) until
# stop_spin(servo). spin_until_next_press(servo, speed) stops at your next button / trigger press or the e-stop. --- #
UNCAPPER_SPEED = 3400   # steps/s, -3400..3400
UNCAPPER_ACC = 0      # speeding up (units of 100 steps/s^2)

# --- UNSCREW_CAP (same as arm_control.py; the robot runs it on its own with these, sent with each uncap). The
# uncapper unscrews at UNCAPPER_SPEED. CAP_DETECT = True: once it has turned MIN_CAP_TURNS, every PROBE_EVERY the
# wrist tries to lift (slowly towards PROBE_RANGE higher). |load| PROBE_LOAD for PROBE_LOAD_TIME = cap still on:
# back down, try again later. Moved LID_FREE_STEPS with the load still under PROBE_LOAD = lid off: the uncapper
# turns RELEASE_TURNS the other way (lets go of the cap), the wrist goes up LID_OFF_LIFT, then pushes down PUSH_DOWN.
# CAP_DETECT = False (fallback): spin CAP_TURNS turns, then let go and push down the same way. Uncapper |load| UNCAPPER_STALL_LOAD for
# UNCAPPER_STALL_TIME (jammed), or CAP_TIMEOUT: it stops and keeps hold of the cap. Either way the sequence goes
# on (UNCAP_BOTTLE: to AWAY_FROM_UNCAPPER, still gripping). --- #
CAP_DETECT = True
UNSCREW_DIRECTION = -1   # h (-1) unscrews, g (+1) lets go (as in arm_control.py)
PROBE_EVERY = 0.5        # seconds between tries
PROBE_RANGE = 150        # steps each try aims up (higher number = up)
PROBE_SPEED = 200        # steps/s while trying (slow, so it stops before it pulls hard)
PROBE_LOAD = 300         # |wrist load| that means the cap is still holding (1..1023)
PROBE_LOAD_TIME = 0.05   # seconds the load must stay high (ignores the spike when it starts moving)
LID_FREE_STEPS = 100     # moved this far up with the load still under PROBE_LOAD = lid off
MIN_CAP_TURNS = 2.5      # no tries before the uncapper has turned this much (a held cap flexes like a spring)
LID_OFF_LIFT = 100       # once it has let go: wrist goes up this far first
PUSH_DOWN = 300          # then pushes the bottle down this far from there (forces the lid down the chute)
WRIST_SPEED = 3000        # steps/s for the push down / lift
CAP_TURNS = 3            # fallback: turns before it lets go
CAP_TIMEOUT = 4.0        # seconds before it gives up (keeps hold of the cap)
RELEASE_TURNS = 2.5      # done: uncapper turns g's way (lets go of the cap)
RELEASE_TIMEOUT = 4.0    # seconds before the let-go spin stops anyway
UNCAPPER_STALL_LOAD = 900   # uncapper |load| that means the cap is jammed (g / h in arm_control.py print it)
UNCAPPER_STALL_TIME = 0.5   # ... for this long. 0 = no jam check

# ==================== WAITS IN SEQUENCES ==================== #
ARRIVE_TIMEOUT = 3.0   # ARRIVED gives up after this many seconds (and skips the rest of the sequence)
SHOULDER_HOME_RANGE = 100     # a shoulder goal this close to HOME's counts as home (until_shoulder_home)

# ==================== DEPOSIT FLICK ==================== #
# --- Deposit flick: LB right after a deposit (LIFT_DEPOSIT) opens the gripper, waits
# FLICK_DELAY, then flicks the wrist up FLICK_UP steps from where it is, so the item drops off cleanly. --- #
FLICK_UP = 0          # wrist_down steps up (higher number = up). 0 = just open
FLICK_SPEED = 3400      # steps/s (-3400..3400)
FLICK_ACC = 0         # 0..254, higher = snappier; 0 = no ramp, the snappiest (Hiwonder's docs, not bench-checked)
FLICK_DELAY = 0.05      # seconds between opening and the flick

# ==================== MANUAL MODE ==================== #
# --- Manual mode: click both sticks to get in, both again to get out. Driving is locked and the sticks move the arm,
# one joint per axis, while held: MANUAL_SPEED towards that end of MANUAL_RANGE. Triggers = gripper open / close, dpad
# left / right = nudge the joint you moved last. The ranges are what the working poses cover (same in arm_control.py).
# They are per joint: they can't stop the arm hitting the robot in a bad combination. --- #
MANUAL_MODE_BUTTONS = ("LEFT_THUMB", "RIGHT_THUMB")   # a macro on one of these runs when it is let go, not on the press
MANUAL_STICK_JOINTS = {"left": (SHOULDER_ID, ELBOW_ID),               # left/right, up/down
                       "right": (WRIST_ROTATE_ID, WRIST_DOWN_ID)}
MANUAL_RANGE = {SHOULDER_ID: (-1760, 2711), ELBOW_ID: (1680, 3170), WRIST_ROTATE_ID: (0, 2080),
                WRIST_DOWN_ID: (1685, 3733), GRIPPER_ID: (min(GRIP_OPEN, GRIP_CLOSED), max(GRIP_OPEN, GRIP_CLOSED))}
MANUAL_SPEED = {SHOULDER_ID: 1500, ELBOW_ID: 800, WRIST_ROTATE_ID: 1500, WRIST_DOWN_ID: 800, GRIPPER_ID: 1500}   # steps/s
MANUAL_DIRECTION = {SHOULDER_ID: 1, ELBOW_ID: -1, WRIST_ROTATE_ID: 1, WRIST_DOWN_ID: 1,   # 1 = stick right / up adds
                    GRIPPER_ID: 1 if GRIP_CLOSED > GRIP_OPEN else -1}                     # steps. Backwards? flip it
MANUAL_NAMES = {SHOULDER_ID: "shoulder", ELBOW_ID: "elbow", WRIST_ROTATE_ID: "wrist rotate",
                WRIST_DOWN_ID: "wrist down", GRIPPER_ID: "gripper"}
MANUAL_ACC = 50             # 0..254 (units of 100 steps/s^2)
MANUAL_NUDGE = 40           # steps per dpad tap
MANUAL_NUDGE_BUTTONS = {"DPAD_LEFT": -1, "DPAD_RIGHT": 1}
MANUAL_STICK_PRESSED = 0.5  # stick travel (0..1) that moves a joint ...
MANUAL_STICK_RELEASED = 0.3 # ... and where it stops again
STICK_CENTRED = 0.08        # after a mode change the sticks do nothing until they are back inside this

# ==================== CONTROLLER INPUTS ==================== #
# --- Triggers: one tap past TRIGGER_PRESSED runs its macro to the end (no need to hold it). It must drop below
# TRIGGER_RELEASED before it can tap again, so a trigger resting near the threshold doesn't fire twice. --- #
TRIGGER_PRESSED = 0.5    # trigger travel (0..1)
TRIGGER_RELEASED = 0.2

# in order of indexing
BUTTON_ORDER = [
    "DPAD_UP", "DPAD_DOWN", "DPAD_LEFT", "DPAD_RIGHT",
    "START", "BACK", "LEFT_THUMB", "RIGHT_THUMB",
    "LEFT_SHOULDER", "RIGHT_SHOULDER", "A", "B", "X", "Y",
]
TRIGGERS = ["LEFT_TRIGGER", "RIGHT_TRIGGER"]   # usable in BUTTON_MACROS like buttons

ZERO_YAW_BUTTON = "BACK" #view button on the left
CLEAR_ERRORS_BUTTON = "START" #menu button on the right
ARM_ESTOP_BUTTON = "DPAD_DOWN"  # arm e-stop: stops every macro, servos freeze where they are
ARM_ESTOP_CLEAR_BUTTON = "DPAD_UP"  # clears the e-stop; nothing runs until then
DRIVE_MODE_BUTTON = "Y"  # toggles field-oriented <-> robot-relative drive (stick up = towards the arm side)
RUMBLE = 0.3            # controller vibration when you zero the yaw or press the arm e-stop: 0..1 of full strength, 0 = off
RUMBLE_TIME = 0.15      # seconds it vibrates

robot_relative = ROBOT_RELATIVE_AT_START
drive_mode_prev = False
robot_yaw = 0.0

def pose(pos, speed=None, acc=None):
    """Arm pose: lists in ARM_IDS order (None = leave that servo alone), or one number for every servo.
    4096 steps = one full revolution."""
    return {"pos": pos, "speed": ARM_SPEED if speed is None else speed, "acc": ARM_ACC if acc is None else acc}


class by:
    """In a pose's positions: that servo's current position + amount (the robot reads it just before the move).
    eg. pose([None, by(200), None, None, by(-150), None]) = elbow 200 further, wrist_down 150 back."""
    def __init__(self, amount):
        self.amount = amount

    def __repr__(self):
        return f"by({self.amount:+d})"

# ==================== POSES ==================== #
# --- Poses (same as arm_control.py; lists in ARM_IDS order, None = leave that servo alone).
# An arm pose that sets the gripper too overrides it (it interrupts a GRIP / OPEN and ends a grip's squeeze). --- #
#             gripper elbow shoulder wrist_rot wrist_down uncapper
HOME = pose([1250,  3170,   1000,   None, 1625, None],    speed=[400, 1040, 4000, 4000, 2000, 500])
HOME_HOLDING = pose([None] + HOME["pos"][1:], speed=HOME["speed"])   # HOME, gripper left as it is
LIFT = pose([None, 2158, None, None, None, None], speed=[0,2500,1500,0, 300, 0]) #2.0:1.00 ratioR
LIFT_DEPOSIT = pose([None, 2500, 1000, None, 2286, None], speed=[0,1000,1500,0, 2000, 0])  #2.0:1.00 ratioR (from front)
TO_UNCAPPER = pose([None, 2200, 3911, None, 2015, None], speed=[1905,500,4000,0, 0, 0])  #127:493:261 rtio
TO_UNCAPPER_2 = pose([None, 2200, None, None, 1865, None], speed=[1905,500,4000,0, 0, 0])  #127:493:261 rtio
AWAY_FROM_UNCAPPER = pose([None, 2200, None, None, 2230, None], speed=[1905,500,4000,0, 0, 0])
REVERSE_SHOULDER = pose([None, None, 1000, None, None, None], speed=[0,1500,8000,0, 1000, 0]) #2.0:1.00 ratio
REVERSE_LIFT = pose([None, 3170, 1000, None, 1748, None], speed=[0,1400,8000,0, 1000, 0])
ROTATE_GRIPPER_1 = pose([None, None, None, 0, None, None], speed=[0,0,0,2000, 0, 0])
ROTATE_GRIPPER_2 = pose([None, None, None, 2080, None, None], speed=[0,0,0,2000, 0, 0])

UNLIDDER_SHOULDER = pose([None, 2170, -1760, None, None, None], speed=[0, 0,2000,0,0,0])
UNLIDDER_PREPARE = pose([None, 2700, -1760, None, 2100, None], speed=[0, 3000,2000,0,3000,0])
UNLIDDER_PREPARE_2 = pose([None, None, -1760, None, 1835, None], speed=[0, 0,1000,0,3000,0])
UNLIDDER_REMOVE = pose([None, 2170, -1760, None, 2070, None], speed=[0, 3000,2000,0,500,0])
UNLIDDER_POSES = [UNLIDDER_SHOULDER, UNLIDDER_PREPARE, UNLIDDER_PREPARE_2, UNLIDDER_REMOVE]

PUSHING_FLICK = pose([None, None, None, None, by(-100), None], speed=[GRIP_SPEED, 0, 0, 0, 2000, 0])   # after the
                                                                                    # regrip, before UNSCREW_CAP
FLICK = pose([None, None, None, None, by(FLICK_UP), None], speed=[0, 0, 0, 0, FLICK_SPEED, 0],
             acc=[0, 0, 0, 0, FLICK_ACC, 0])
FLICK_DOWN = pose([None, None, None, None, by(-FLICK_UP), None], speed=[0, 0, 0, 0, -FLICK_SPEED, 0],
             acc=[0, 0, 0, 0, FLICK_ACC, 0])

# ==================== GRIPPER STEPS ==================== #
# --- Gripper steps (on a button, or inside a sequence). GRIP and OPEN never make a sequence wait.
# GRIP_THEN_CHECK in a sequence: closes until it grips, keeps squeezing with that force, and the sequence goes on once
# the robot reports how it ended, gripped or not. Poses after it should leave the gripper None, or they end the
# squeeze. --- #
def gripper_pose(position, speed=None, acc=None):
    """Move only the gripper to `position` (a gripper step: runs in the gripper lane)."""
    return {"gripper": position, "speed": GRIP_SPEED if speed is None else speed,
            "acc": ARM_ACC if acc is None else acc, "grip": False}

def grip(speed=None, acc=None, wait=False, skip_if_empty=True):
    """Close towards GRIP_CLOSED until it grips, then keep squeezing (a gripper step: runs in the gripper lane).
    wait=True: inside a sequence, the sequence waits until it has gripped. If it grips nothing, the rest is skipped.
    skip_if_empty=False: it waits for the result but goes on either way (an if_grip_between after it decides)."""
    return dict(gripper_pose(GRIP_CLOSED, speed, acc), grip=True, wait=wait, skip_if_empty=skip_if_empty)

GRIP = grip()
OPEN = gripper_pose(GRIP_OPEN)
GRIP_THEN_CHECK = grip(wait=True, skip_if_empty=False)   # follow it with an if_grip_between
SQUEEZE_HARD = {"squeeze": True}   # after a grip: full torque on the gripper (no move) until it next moves

UNCAP_DROP = gripper_pose(round(GRIP_OPEN + UNCAP_DROP_TRAVEL * (GRIP_CLOSED - GRIP_OPEN)), UNCAP_DROP_SPEED)

# ==================== UNCAPPER STEPS ==================== #
def spin(servo_id, speed, acc=None):
    """Velocity mode: servo_id turns nonstop at speed (steps/s, sign = direction) until stop_spin(servo_id).
    Runs on its own, next to the arm and gripper, so the sequence goes straight on."""
    return {"spin": servo_id, "speed": speed, "acc": UNCAPPER_ACC if acc is None else acc, "until_press": False}

def spin_until_next_press(servo_id, speed, acc=None):
    """spin(), stopped by your next button / trigger press (that press then also runs its own macro)."""
    return dict(spin(servo_id, speed, acc), until_press=True)

def stop_spin(servo_id):
    """Stop a spin: it brakes, holds where it stopped and goes back to position mode."""
    return {"stop_spin": servo_id}

UNCAPPER_TEST_CW = spin_until_next_press(UNCAPPER_ID, UNCAPPER_SPEED)
UNCAPPER_TEST_CCW = spin_until_next_press(UNCAPPER_ID, -UNCAPPER_SPEED)
UNSCREW_CAP = {"uncap": True}   # in a sequence: the robot unscrews the cap (UNSCREW_CAP block), the sequence waits

# ==================== WAIT / STOP STEPS ==================== #
ARRIVED = {"arrived": True}   # in a sequence: wait until the last pose has got there (skips the rest if it stalls;
                              # a gripper that didn't open a bit is opened all the way instead)

def until_shoulder_home(seconds):
    """In a sequence: wait until `seconds` after the shoulder was sent home. No wait if it has been there longer."""
    return {"shoulder_home": seconds}

def give_up(why):
    """In a sequence: log `why` as a warning and skip the rest of the sequence (the arm stays where it is)."""
    return {"give_up": why}

# ==================== BRANCHES ==================== #
# --- Branches: a step that picks what to run when it is reached (in a sequence) or pressed (on a button).
# `then` / `otherwise` can be a pose, a gripper step, a sequence, or [] (nothing). They nest. --- #
def if_slim(slim, otherwise):
    """`slim` if the gripper's last grip stopped past SLIM_BLOCK_POS (a slim wooden block), else `otherwise`.
    If the gripper has moved since its last grip, it counts as not slim. So does the same button pressed more than
    SLIM_IGNORED_AFTER times in a row (the grip was misread)."""
    return {"if": "slim", "then": slim, "otherwise": otherwise}

def if_last_pose(pose, then, otherwise):
    """`then` if the last arm pose sent was `pose` (eg. TO_UNCAPPER_2, or a list of poses: any of them), else
    `otherwise`. The arm counts as being at that pose from when it is sent, even if it is still on its way."""
    return {"if": "last_pose", "pose": pose, "then": then, "otherwise": otherwise}

def if_grip_between(lo, hi, then, otherwise):
    """`then` if the gripper's last grip gripped and stopped between lo and hi (eg. BOTTLE_GRIP), else `otherwise`
    (closed on nothing, timed out, or stopped outside the range)."""
    if not lo < hi:
        raise SystemExit(f"if_grip_between({lo}, {hi}): needs lo < hi")
    return {"if": "grip_between", "lo": lo, "hi": hi, "then": then, "otherwise": otherwise}

def if_running(then, otherwise):
    """On a button: `then` if a sequence (or the robot's unscrew) was still running when it was pressed, else
    `otherwise`. The press has already stopped it either way."""
    return {"if": "running", "then": then, "otherwise": otherwise}

def if_gripping(then, otherwise):
    """`then` if the last gripper command was a grip (RB, or a grip in a sequence), else `otherwise` (it was an
    open, or nothing yet)."""
    return {"if": "gripping", "then": then, "otherwise": otherwise}

def alternate(first, second):
    """`first` and `second` in turn, one per press. The first press picks whichever is further from where the
    script last sent those servos (`first` if it hasn't sent them yet)."""
    return {"if": "alternate", "then": first, "otherwise": second, "last": None}

# ==================== SEQUENCES ==================== #
# --- Sequences: lists of poses, gripper steps and waits --- #
PICK_UP = [LIFT, 0.8, if_slim(slim=[], otherwise=[TO_UNCAPPER, TO_UNCAPPER_2])]   # slim block: just lift it

def unscrew_if_on_bottle(tries_left=REGRIP_TRIES):
    """After a GRIP_THEN_CHECK: unscrew if it stopped in BOTTLE_GRIP. Otherwise open, back up to TO_UNCAPPER, down
    to TO_UNCAPPER_2 and regrip (tries_left more times), then give up with a warning."""
    if tries_left == 0:
        retry = give_up(f"regrip still not on the bottle after {REGRIP_TRIES} retries (BOTTLE_GRIP {BOTTLE_GRIP}): "
                        "nothing unscrewed")
    else:
        retry = [OPEN, ARRIVED, TO_UNCAPPER, ARRIVED, TO_UNCAPPER_2, ARRIVED, GRIP_THEN_CHECK,
                 unscrew_if_on_bottle(tries_left - 1)]
    return if_grip_between(*BOTTLE_GRIP, then=[1.0, PUSHING_FLICK, 1.0, UNSCREW_CAP, AWAY_FROM_UNCAPPER],
                           otherwise=retry)

# from PICK_UP: seated at TO_UNCAPPER_2 still holding, open a little, regrip, unscrew only if the regrip is on the bottle
UNCAP_BOTTLE = [TO_UNCAPPER_2, ARRIVED, UNCAP_DROP, ARRIVED, UNCAP_DROP_WAIT, GRIP_THEN_CHECK, unscrew_if_on_bottle()]
PUT_DOWN = [REVERSE_SHOULDER, until_shoulder_home(0.8), REVERSE_LIFT, HOME_HOLDING]   # keeps hold of the bottle: OPEN lets go
GO_DEPOSIT_FROM_UNCAPPER = [AWAY_FROM_UNCAPPER,0.8, REVERSE_SHOULDER, 0.8, LIFT_DEPOSIT]
UNLID_SEQ = [SQUEEZE_HARD, LIFT, 1.0, UNLIDDER_SHOULDER, 2.0, UNLIDDER_PREPARE, 2.0, UNLIDDER_PREPARE_2, 2.0, UNLIDDER_REMOVE]
GO_HOME_FROM_UNLIDDER = [UNLIDDER_REMOVE, 1.0, REVERSE_SHOULDER, 1.0, REVERSE_LIFT, HOME_HOLDING]
GO_DEPOSIT_FROM_UNLIDDER = [UNLIDDER_REMOVE, 1.0, REVERSE_SHOULDER, 1.0, LIFT_DEPOSIT]
OPEN_AND_FLICK = [OPEN, FLICK_DELAY, FLICK, 0.2, FLICK_DOWN] if FLICK_UP else OPEN   # after a deposit, open

UNCAP_OR_OPEN = if_last_pose([TO_UNCAPPER_2, PUSHING_FLICK],
                             then=if_gripping(then=UNCAP_BOTTLE, otherwise=OPEN),
                             otherwise=if_last_pose(LIFT_DEPOSIT, then=OPEN_AND_FLICK,
                                                    otherwise=OPEN))
DEPOSIT = if_last_pose([TO_UNCAPPER, TO_UNCAPPER_2, PUSHING_FLICK, AWAY_FROM_UNCAPPER], then=GO_DEPOSIT_FROM_UNCAPPER,
                       otherwise=if_last_pose(UNLIDDER_POSES, then=GO_DEPOSIT_FROM_UNLIDDER,
                                              otherwise=LIFT_DEPOSIT))
GO_HOME = if_last_pose(UNLIDDER_POSES, then=GO_HOME_FROM_UNLIDDER, otherwise=PUT_DOWN)
ROTATE_GRIPPER = alternate(ROTATE_GRIPPER_1, ROTATE_GRIPPER_2)
LET_GO_OR_UNCAP_OR_OPEN = if_running(then=OPEN, otherwise=UNCAP_OR_OPEN)

# ==================== BUTTONS ==================== #
# --- Button / trigger -> macro (a pose, a gripper step, or a sequence). One press or trigger tap runs it to the
# end. The newest press always wins: it stops whatever sequence is running (and the robot's unscrew), drops the
# targets that sequence still had waiting, then runs its own macro from wherever the arm is. The e-stop freezes
# everything instead. --- #
BUTTON_MACROS = {
    "LEFT_TRIGGER":   PICK_UP,
    "LEFT_SHOULDER":  LET_GO_OR_UNCAP_OR_OPEN,   # while a sequence runs (eg. an uncap going wrong): stop it and open,
                                                 # the bottle drops back into the holder. Otherwise: at
                                                 # TO_UNCAPPER_2 and gripping, uncap (after a let-go: RB, then LB to
                                                 # retry); after a deposit open + flick; anywhere else open
    "RIGHT_TRIGGER":  GO_HOME,             # from the unlidder: back out first; anywhere else: PUT_DOWN
    "RIGHT_SHOULDER": GRIP,
    "A":              ROTATE_GRIPPER,
    "B":              DEPOSIT,             # from the uncapper / from the unlidder / from anywhere else
    "DPAD_RIGHT":     UNCAPPER_TEST_CW,    # uncapper test: spins until your next press
    "DPAD_LEFT":      UNCAPPER_TEST_CCW,
    "RIGHT_THUMB":    UNLID_SEQ,           # right stick click, runs when you let go (both sticks = manual mode);
                                           # then RT = home, B = deposit (both back out first)
}


ODRIVE_ERRORS = {
    0x00000001: "INITIALIZING",
    0x00000002: "SYSTEM_LEVEL",
    0x00000004: "TIMING_ERROR",
    0x00000008: "MISSING_ESTIMATE",
    0x00000010: "BAD_CONFIG",
    0x00000020: "DRV_FAULT",
    0x00000040: "MISSING_INPUT",
    0x00000100: "DC_BUS_OVER_VOLTAGE",
    0x00000200: "DC_BUS_UNDER_VOLTAGE",
    0x00000400: "DC_BUS_OVER_CURRENT",
    0x00000800: "DC_BUS_OVER_REGEN_CURRENT",
    0x00001000: "CURRENT_LIMIT_VIOLATION",
    0x00002000: "MOTOR_OVER_TEMP",
    0x00004000: "INVERTER_OVER_TEMP",
    0x00008000: "VELOCITY_LIMIT_VIOLATION",
    0x00010000: "POSITION_LIMIT_VIOLATION",
    0x01000000: "WATCHDOG_TIMER_EXPIRED",
    0x02000000: "ESTOP_REQUESTED",
    0x04000000: "SPINOUT_DETECTED",
    0x08000000: "BRAKE_RESISTOR_DISARMED",
    0x10000000: "THERMISTOR_DISCONNECTED",
    0x40000000: "CALIBRATION_ERROR",
}

MOTOR_NAMES = ["TRodrv1", "TLodrv2", "BLodrv3", "BRodrv4"]
lastErrors = [0, 0, 0, 0]

# --- ODrive spinout / current-limit watch. The robot sends each ODrive's Get_Powers / Get_Iq peaks (MOTOR_PWR),
# plotted under robot/motors/<name>/power and /iq next to its velocity command and estimate. Each ODrive's
# spinout thresholds [W] and current limits [A] come from odrive_settings.py (the same values odrive_setup.py writes
# to the ODrives). They are drawn as lines on those plots. The ODrive trips SPINOUT_DETECTED when mechanical power
# drops below the mechanical threshold while electrical power is above the electrical one (it is drawing power but
# the motor works against its own motion), and CURRENT_LIMIT_VIOLATION when the measured current goes over
# current_hard_max. A setting odrive_settings.py leaves to the ODrive is None here: not drawn and not checked. --- #
def odrive_setting_by_motor(path):
    return {settings_name: odrive_settings.node_number(node, path)
            for node, settings_name in odrive_settings.NODE_NAMES.items()}
SPINOUT_ELECTRICAL_POWER_THRESHOLD = odrive_setting_by_motor(odrive_settings.SPINOUT_ELECTRICAL_POWER_THRESHOLD_PATH)
SPINOUT_MECHANICAL_POWER_THRESHOLD = odrive_setting_by_motor(odrive_settings.SPINOUT_MECHANICAL_POWER_THRESHOLD_PATH)
CURRENT_SOFT_MAX = odrive_setting_by_motor(odrive_settings.CURRENT_SOFT_MAX_PATH)
CURRENT_HARD_MAX = odrive_setting_by_motor(odrive_settings.CURRENT_HARD_MAX_PATH)
SPINOUT_ZONE_WARN_EVERY = 1.0   # seconds between "spinout zone" warnings per motor
MOTOR_POWER_HISTORY = 20        # telemetry windows (50 ms each) kept per motor for the summary on a fault
motor_power_history = [[] for _ in MOTOR_NAMES]   # [(time, window dict, vel estimate)]
motor_power_fault_pending = [None] * len(MOTOR_NAMES)   # error text to summarise once its power window arrives
motor_power_last_warn = [0.0] * len(MOTOR_NAMES)
motor_power_seen = [False] * len(MOTOR_NAMES)
motor_power_first_time = None
motor_power_silence_warned = False
last_motor_vel = [0.0] * len(MOTOR_NAMES)
MOTOR_FAULT_BITS = 0x00001000 | 0x04000000   # CURRENT_LIMIT_VIOLATION, SPINOUT_DETECTED

controllerConnected = False

set_deadzone(DEADZONE_TRIGGER, 10)


# --- arm state --- #
arm_steps = []
arm_index = 0
arm_next_time = 0.0
arm_macro_name = ""
arm_grip_wait = None      # {"n", "acked", "start"}
arm_prev_buttons = {}
trigger_armed = {name: True for name in TRIGGERS}
arm_n = random.randint(1, 60000)   # random start so a restarted script can't repeat the slave's last n
arm_target = None         # resent until acked
arm_queue = []
run_counter = 0           # each button press / sequence start gets its own run id
arm_seq_run = 0           # run id of the sequence in the arm lane
arm_acked_n = None
arm_config_time = 0.0
tx_seq = 0
frame_reader = proto.FrameReader()
arm_estop_held = False
arm_estopped = False
zero_yaw_held = False
rumble_until = None          # time.time() the controller vibration stops
spin_stop_on_press = set()   # servo ids spin_until_next_press is turning
arm_arrive_wait = None       # ARRIVED in progress: {"start", "mask"}
arm_cap_wait = None          # UNSCREW_CAP in progress: {"start", "n", "acked"}
robot_cap_state = 0          # Telem.capState
robot_cap_tries = 0
arm_was_running_at_press = False   # if_running() reads this
shoulder_home_since = None    # time.time() the shoulder was sent home (None = sent elsewhere, stopped, or not known)
arm_last_sent = {}           # servo id -> last position the script sent it (alternate() picks with this)
arm_ack_time = None          # time.time() the robot first acked the target in flight
robot_arm_moving = 0         # Telem.armMoving
gripper_squeezing = False    # last gripper goal sent was a grip: it is meant to stop short, ARRIVED doesn't wait on it
last_macro_button = None
same_button_presses = 0      # in a row (if_slim reads this)
manual_mode = False
manual_chord_held = False        # both sticks were clicked: nothing more from them until both are up
manual_wait_sticks = False       # sticks ignored (arm and drive) until centred
manual_wait_triggers = False     # triggers ignored until both are let go
manual_wanted = {}               # servo id -> 1 / -1 (more / fewer steps) the sticks and triggers ask for now
manual_moving = {}               # servo id -> direction the robot was last told (0 = may have missed it), until its stop
manual_last_joint = None         # the dpad nudges this one
manual_shoulder_turned = False   # with the stick, since manual mode started: the last pose is forgotten on the way out


def arm_flatten(step, out):
    if isinstance(step, dict):
        out.append(step)
    elif isinstance(step, (int, float)):
        out.append(float(step))
    elif isinstance(step, list):
        for s in step:
            arm_flatten(s, out)
    else:
        raise TypeError(f"unknown arm step: {step!r}")
    return out

def arm_first_n(value):
    return list(value[:len(ARM_IDS)]) if isinstance(value, list) else [value] * len(ARM_IDS)


def arm_clamp_speed(sp):
    return max(-3400, min(3400, sp))


def is_uncap_step(step):
    return isinstance(step, dict) and "uncap" in step


def is_squeeze_step(step):
    return isinstance(step, dict) and "squeeze" in step


def is_spin_step(step):
    return isinstance(step, dict) and ("spin" in step or "stop_spin" in step)


def is_gripper_step(step):
    return isinstance(step, dict) and "gripper" in step


def is_branch(step):
    return isinstance(step, dict) and "if" in step


arm_speed_warned = set()


def limits_for(sid):
    return SERVO_LIMITS.get(sid, ARM_LIMITS)


def arm_check(step, name):
    for s in arm_flatten(step, []):
        if not isinstance(s, dict):
            if s < 0:
                raise SystemExit(f"{name}: wait {s} s is negative")
            continue
        if is_branch(s):
            arm_check(s["then"], f"{name} if_{s['if']}(then)")
            arm_check(s["otherwise"], f"{name} if_{s['if']}(otherwise)")
            continue
        if "arrived" in s or is_uncap_step(s) or "give_up" in s or is_squeeze_step(s) or "shoulder_home" in s:
            continue
        if is_spin_step(s):
            sid = s.get("spin", s.get("stop_spin"))
            if sid not in ARM_IDS:
                raise SystemExit(f"{name}: spin servo {sid} is not in ARM_IDS {ARM_IDS}")
            if "spin" in s and (not isinstance(s["speed"], int) or not -3400 <= s["speed"] <= 3400
                                or not 0 <= s["acc"] <= 254):
                raise SystemExit(f"{name}: spin servo {sid} needs a whole speed -3400..3400 and acc 0..254")
            continue
        if is_gripper_step(s):
            checks = [(GRIPPER_ID, s["gripper"], s["speed"], s["acc"])]
        else:
            for field in ("pos", "speed", "acc"):
                val = s[field]
                if isinstance(val, list) and len(val) < len(ARM_IDS):
                    raise SystemExit(f"{name}: '{field}' has {len(val)} values, ARM_IDS has {len(ARM_IDS)}")
            checks = zip(ARM_IDS, arm_first_n(s["pos"]), arm_first_n(s["speed"]), arm_first_n(s["acc"]))
        for sid, p, sp, a in checks:
            lo, hi = limits_for(sid)
            if isinstance(p, by):
                if not isinstance(p.amount, int):
                    raise SystemExit(f"{name}: servo {sid} by({p.amount!r}): by() needs a whole number of steps")
                if not -32768 <= p.amount <= 32767:
                    raise SystemExit(f"{name}: servo {sid} {p!r} is too far for one move (max 32767)")
            elif p is not None and not lo <= p <= hi:
                where = "SERVO_LIMITS" if sid in SERVO_LIMITS else "ARM_LIMITS"
                raise SystemExit(f"{name}: servo {sid} position {p} is outside its {where} {(lo, hi)}")
            if p is not None and not -3400 <= sp <= 3400 and (id(s), sid) not in arm_speed_warned:
                arm_speed_warned.add((id(s), sid))
                print(f"WARNING {name}: servo {sid} speed {sp} is outside -3400..3400, runs at {arm_clamp_speed(sp)}")
            if not 0 <= a <= 254:
                raise SystemExit(f"{name}: servo {sid} acc {a} is outside 0..254")


def arm_check_config():
    if not 1 <= len(ARM_IDS) <= ARM_MAX_SERVOS:
        raise SystemExit(f"ARM_IDS needs 1..{ARM_MAX_SERVOS} servos, has {len(ARM_IDS)}")
    for what, (lo, hi) in [("ARM_LIMITS", ARM_LIMITS)] + [(f"SERVO_LIMITS[{sid}]", l) for sid, l in SERVO_LIMITS.items()]:
        if not -30719 <= lo < hi <= 30719:
            raise SystemExit(f"{what} {(lo, hi)} must be min < max within -30719..30719 (0, 0 freezes the servo)")
    unknown = [sid for sid in SERVO_LIMITS if sid not in ARM_IDS]
    if unknown:
        raise SystemExit(f"SERVO_LIMITS has servo(s) {unknown}, which are not in ARM_IDS {ARM_IDS}")
    if not 0 <= ARM_ACC <= 254 or not -3400 <= ARM_SPEED <= 3400:
        raise SystemExit("ARM_ACC must be 0..254 and ARM_SPEED -3400..3400")
    if len(set(ARM_IDS)) != len(ARM_IDS):
        raise SystemExit(f"ARM_IDS {ARM_IDS} has the same ID twice")
    if GRIPPER_ID not in ARM_IDS:
        raise SystemExit(f"GRIPPER_ID {GRIPPER_ID} must be in ARM_IDS {ARM_IDS}")
    lo, hi = limits_for(GRIPPER_ID)
    for name in ("GRIP_OPEN", "GRIP_CLOSED", "SLIM_BLOCK_POS"):
        if not lo <= globals()[name] <= hi:
            raise SystemExit(f"{name} {globals()[name]} is outside the gripper's limits {(lo, hi)}")
    if not 1 <= GRIP_LOAD <= 1023 or not 0 <= GRIP_LOAD_TIME <= 65 or not 0 < GRIP_TIMEOUT <= 65:
        raise SystemExit("GRIP_LOAD must be 1..1023, GRIP_LOAD_TIME 0..65 s, GRIP_TIMEOUT up to 65 s")
    if not -3400 <= GRIP_SPEED <= 3400 or not 0 <= GRIP_HOLD_MAX <= 1000:
        raise SystemExit("GRIP_SPEED must be -3400..3400, GRIP_HOLD_MAX 0..1000")
    if not min(GRIP_OPEN, GRIP_CLOSED) < SLIM_BLOCK_POS < max(GRIP_OPEN, GRIP_CLOSED):
        raise SystemExit(f"SLIM_BLOCK_POS {SLIM_BLOCK_POS} must be between GRIP_OPEN and GRIP_CLOSED")
    if not isinstance(SLIM_IGNORED_AFTER, int) or SLIM_IGNORED_AFTER < 0:
        raise SystemExit("SLIM_IGNORED_AFTER must be a whole number, 0 or more")
    if not 0 <= GRIP_EMPTY_MARGIN < abs(GRIP_CLOSED - GRIP_OPEN) or gripper_closed_on_nothing(SLIM_BLOCK_POS):
        raise SystemExit(f"GRIP_EMPTY_MARGIN {GRIP_EMPTY_MARGIN}: a grip stopping at SLIM_BLOCK_POS {SLIM_BLOCK_POS} "
                         f"would count as closed on nothing (GRIP_CLOSED {GRIP_CLOSED}): make the margin smaller")
    if not isinstance(REGRIP_TRIES, int) or REGRIP_TRIES < 0:
        raise SystemExit("REGRIP_TRIES must be a whole number, 0 or more")
    if not 1 <= STALL_LOAD <= 1023 or not 0 <= STALL_TIME <= 65 or not 1 <= STALL_PROGRESS <= 4095:
        raise SystemExit("STALL_LOAD must be 1..1023, STALL_TIME 0..65 s, STALL_PROGRESS 1..4095")
    if not 0 <= TRIGGER_RELEASED < TRIGGER_PRESSED <= 1:
        raise SystemExit("need 0 <= TRIGGER_RELEASED < TRIGGER_PRESSED <= 1")
    for name in ("WRIST_DOWN_ID", "UNCAPPER_ID"):
        if globals()[name] not in ARM_IDS:
            raise SystemExit(f"{name} {globals()[name]} must be in ARM_IDS {ARM_IDS} (UNSCREW_CAP uses it)")
    if UNSCREW_DIRECTION not in (1, -1) or not 0 < abs(UNCAPPER_SPEED) <= 3400 or not 0 <= UNCAPPER_ACC <= 254:
        raise SystemExit("UNSCREW_DIRECTION must be 1 or -1, UNCAPPER_SPEED 1..3400, UNCAPPER_ACC 0..254")
    if not 0 < LID_FREE_STEPS < PROBE_RANGE <= 30000 or not 0 < PROBE_SPEED <= 3400 or not 0 < WRIST_SPEED <= 3400:
        raise SystemExit("need 0 < LID_FREE_STEPS < PROBE_RANGE, PROBE_SPEED / WRIST_SPEED 1..3400")
    if not 1 <= PROBE_LOAD <= 1023 or not 1 <= UNCAPPER_STALL_LOAD <= 1023:
        raise SystemExit("PROBE_LOAD / UNCAPPER_STALL_LOAD must be 1..1023")
    if not 0 <= PUSH_DOWN <= 30000 or not 0 <= LID_OFF_LIFT <= 30000:
        raise SystemExit("PUSH_DOWN / LID_OFF_LIFT must be 0..30000")
    for name in ("PROBE_EVERY", "PROBE_LOAD_TIME", "RELEASE_TIMEOUT", "CAP_TIMEOUT", "UNCAPPER_STALL_TIME"):
        if not 0 <= globals()[name] <= 65:
            raise SystemExit(f"{name} must be 0..65 s")
    for name in ("MIN_CAP_TURNS", "RELEASE_TURNS", "CAP_TURNS"):
        if not 0 <= globals()[name] <= 655:
            raise SystemExit(f"{name} must be 0..655 turns")
    if CAP_TIMEOUT <= 0 or (not CAP_DETECT and CAP_TURNS <= 0):
        raise SystemExit("CAP_TIMEOUT must be above 0 (and CAP_TURNS too with CAP_DETECT off)")


def manual_check_config():
    for sid, name in MANUAL_NAMES.items():
        (lo, hi), (limit_lo, limit_hi) = MANUAL_RANGE[sid], limits_for(sid)
        if not limit_lo <= lo < hi <= limit_hi:
            raise SystemExit(f"MANUAL_RANGE {name} {(lo, hi)} must be min < max inside its limits {(limit_lo, limit_hi)}")
        if not 1 <= MANUAL_SPEED[sid] <= 3400 or MANUAL_DIRECTION[sid] not in (1, -1):
            raise SystemExit(f"manual mode {name}: MANUAL_SPEED must be 1..3400, MANUAL_DIRECTION 1 or -1")
    if not 0 <= MANUAL_ACC <= 254 or not 1 <= MANUAL_NUDGE <= 4095:
        raise SystemExit("MANUAL_ACC must be 0..254, MANUAL_NUDGE 1..4095")
    if not 0 < STICK_CENTRED <= MANUAL_STICK_RELEASED < MANUAL_STICK_PRESSED < 1:
        raise SystemExit("need 0 < STICK_CENTRED <= MANUAL_STICK_RELEASED < MANUAL_STICK_PRESSED < 1")


def is_macro(value):
    if isinstance(value, dict):
        return any(k in value for k in ("pos", "gripper", "if", "spin", "stop_spin", "arrived", "uncap", "give_up", "squeeze",
                                     "shoulder_home"))
    if not isinstance(value, list):
        return False
    try:
        steps = arm_flatten(value, [])
    except TypeError:
        return False
    return any(isinstance(s, dict) for s in steps) and all(is_macro(s) for s in value if isinstance(s, dict))


def arm_check_macros():
    for name, value in list(globals().items()):
        if name.isupper() and is_macro(value):
            arm_check(value, name)
    reserved = (ARM_ESTOP_BUTTON, ARM_ESTOP_CLEAR_BUTTON, ZERO_YAW_BUTTON, CLEAR_ERRORS_BUTTON, DRIVE_MODE_BUTTON)
    for name, macro in BUTTON_MACROS.items():
        if name not in BUTTON_ORDER + TRIGGERS:
            raise SystemExit(f"BUTTON_MACROS: '{name}' is not a button ({', '.join(BUTTON_ORDER + TRIGGERS)})")
        if name in reserved:
            raise SystemExit(f"BUTTON_MACROS: '{name}' is already the e-stop / clear e-stop / zero yaw / clear errors"
                             " / drive mode button")
        arm_check(macro, f"BUTTON_MACROS['{name}']")


def arm_config_record():
    grip_cfg = (GRIP_LOAD, round(GRIP_LOAD_TIME * 1000), GRIP_HOLD_MAX, round(GRIP_TIMEOUT * 1000))
    stall_cfg = (STALL_LOAD, round(STALL_TIME * 1000), STALL_PROGRESS)
    start_mask = sum(1 << i for i, sid in enumerate(ARM_IDS) if sid in START_RELATIVE)
    return proto.arm_config_record(ARM_IDS, [SERVO_LIMITS.get(sid) for sid in ARM_IDS], KP, KI, KD, grip_cfg,
                                   stall_cfg, start_mask, START_TOKEN)


def arm_uncap_record():
    return proto.arm_uncap_record(
        arm_target["n"], ARM_IDS.index(WRIST_DOWN_ID), ARM_IDS.index(UNCAPPER_ID), UNSCREW_DIRECTION * abs(UNCAPPER_SPEED),
        UNCAPPER_ACC, CAP_DETECT, PROBE_EVERY, PROBE_RANGE, PROBE_SPEED, PROBE_LOAD, PROBE_LOAD_TIME, LID_FREE_STEPS,
        MIN_CAP_TURNS, PUSH_DOWN, LID_OFF_LIFT, WRIST_SPEED, RELEASE_TURNS, RELEASE_TIMEOUT, CAP_TURNS, CAP_TIMEOUT,
        UNCAPPER_STALL_LOAD, UNCAPPER_STALL_TIME if UNCAPPER_STALL_TIME > 0 else 0)


def arm_target_record():
    if arm_target.get("uncap"):
        return arm_uncap_record()
    if arm_target.get("stop"):
        return proto.arm_target_record(arm_target["n"], stop=True, stop_mask=arm_target.get("mask", 0))
    pos = [p.amount if isinstance(p, by) else p - START_RELATIVE[sid] if p is not None and sid in START_RELATIVE
           and not arm_target.get("spin") and not arm_target.get("spin_stop") and not arm_target.get("squeeze") else p
           for sid, p in zip(ARM_IDS, arm_target["p"])]   # start-relative servos: steps from their start
    rel = [isinstance(p, by) for p in arm_target["p"]]
    return proto.arm_target_record(arm_target["n"], pos, arm_target["s"], arm_target["a"],
                                   grip=arm_target.get("grip", False), rel=rel, spin=arm_target.get("spin", False),
                                   spin_stop=arm_target.get("spin_stop", False),
                                   squeeze=arm_target.get("squeeze", False), manual=arm_target.get("manual", False))


def arm_check_packet_size():
    global arm_target
    saved = arm_target
    arm_target = {"n": 1, "p": [0] * len(ARM_IDS), "s": [0] * len(ARM_IDS), "a": [0] * len(ARM_IDS)}
    size = len(proto.encode_packet(0, [proto.cmd_record(0, 0, 0), arm_target_record(), arm_config_record()]))
    arm_target = {"n": 1, "uncap": True}
    size = max(size, len(proto.encode_packet(0, [proto.cmd_record(0, 0, 0), arm_target_record(),
                                                arm_config_record()])))
    arm_target = saved
    if size > proto.MAX_PACKET:
        raise SystemExit(f"worst-case packet is {size} B, over {proto.MAX_PACKET}")


def track_shoulder_home(target):
    global shoulder_home_since
    shoulder = ARM_IDS.index(SHOULDER_ID)
    if target.get("stop"):
        if target["mask"] == 0 or target["mask"] >> shoulder & 1:
            shoulder_home_since = None
        return
    p = target.get("p", [None] * len(ARM_IDS))[shoulder]
    if p is None:
        return
    if target.get("manual") or not isinstance(p, int) or abs(p - HOME["pos"][shoulder]) > SHOULDER_HOME_RANGE:
        shoulder_home_since = None
    elif shoulder_home_since is None:
        shoulder_home_since = time.time()


# --- sending targets: one in flight at a time, at most one queued per lane --- #
def arm_send(target):
    global arm_n, arm_target, arm_ack_time
    arm_n = arm_n % 65535 + 1
    arm_target = dict(target, n=arm_n)
    arm_ack_time = None
    track_shoulder_home(target)
    if target.get("wait") and arm_grip_wait is not None and arm_grip_wait["n"] is None:
        arm_grip_wait["n"] = arm_n
    if target.get("uncap") and arm_cap_wait is not None and arm_cap_wait["n"] is None:
        arm_cap_wait["n"] = arm_n
    t = arm_target
    if t.get("stop"):
        mask = t["mask"]
        print(f"arm n={arm_n}: {'hold servos ' + str([s for i, s in enumerate(ARM_IDS) if mask >> i & 1]) if mask else 'E-STOP'}")
    elif t.get("uncap"):
        print(f"arm n={arm_n}: UNCAP (" + ("lift checks" if CAP_DETECT else f"{CAP_TURNS} turns") + ")")
    elif t.get("squeeze"):
        print(f"arm n={arm_n}: gripper SQUEEZE at full torque")
    elif t.get("spin") or t.get("spin_stop"):
        sid = next(s for s, p in zip(ARM_IDS, t["p"]) if p is not None)
        speed = t["s"][ARM_IDS.index(sid)]
        print(f"arm n={arm_n}: servo {sid} " + (f"SPIN at {speed}" if t.get("spin") else "stop spinning"))
    else:
        print(f"arm n={arm_n} {t['lane']}{' GRIP' if t['grip'] else ''}: pos {t['p']} speed {t['s']} acc {t['a']}")


def arm_queue_target(target):
    if not arm_queue and (arm_target is None or arm_acked_n == arm_target["n"]):
        arm_send(target)
        return
    # a newer press replaces what an older one left waiting in the same lane; steps of one run all stay, in order
    arm_queue[:] = [t for t in arm_queue if t.get("lane") != target.get("lane") or t.get("run") == target.get("run")]
    arm_queue.append(target)


def arm_send_queued():
    if arm_queue and (arm_target is None or arm_acked_n == arm_target["n"]):
        arm_send(arm_queue.pop(0))


def new_run():
    global run_counter
    run_counter += 1
    return run_counter


def arm_set_target(pos, speed, acc, lane, grip=False, wait=False, run=None):
    arm_queue_target({"p": list(pos), "s": [arm_clamp_speed(sp) for sp in speed], "a": list(acc),
                      "grip": grip, "lane": lane, "wait": wait, "run": run})


def run_step(step, run=None):
    global last_arm_pose, gripper_squeezing
    if is_uncap_step(step):
        arm_queue_target({"uncap": True, "lane": "arm", "run": run})
        return
    if is_squeeze_step(step):
        arm_queue_target({"p": [0 if sid == GRIPPER_ID else None for sid in ARM_IDS], "s": [0] * len(ARM_IDS),
                          "a": [0] * len(ARM_IDS), "grip": False, "squeeze": True, "lane": "gripper", "run": run})
        return
    for sid, p in zip(ARM_IDS, [step["gripper"] if sid == GRIPPER_ID else None for sid in ARM_IDS]
                      if is_gripper_step(step) else arm_first_n(step.get("pos", []))):
        if isinstance(p, int):
            arm_last_sent[sid] = p
    if is_spin_step(step):
        sid = step.get("spin", step.get("stop_spin"))
        on = "spin" in step
        arm_queue_target({"p": [0 if s == sid else None for s in ARM_IDS],
                          "s": [step["speed"] if on and s == sid else 0 for s in ARM_IDS],
                          "a": [step["acc"] if on and s == sid else 0 for s in ARM_IDS],
                          "grip": False, "lane": f"spin {sid}", "spin": on, "spin_stop": not on, "run": run})
        if on and step["until_press"]:
            spin_stop_on_press.add(sid)
        else:
            spin_stop_on_press.discard(sid)
        return
    if is_gripper_step(step):
        gripper_squeezing = step["grip"]
        pos = [step["gripper"] if sid == GRIPPER_ID else None for sid in ARM_IDS]
        arm_set_target(pos, arm_first_n(step["speed"]), arm_first_n(step["acc"]), "gripper", step["grip"],
                       step.get("wait", False), run)
    else:
        last_arm_pose = step
        if arm_first_n(step["pos"])[ARM_IDS.index(GRIPPER_ID)] is not None:
            gripper_squeezing = False
        arm_set_target(arm_first_n(step["pos"]), arm_first_n(step["speed"]), arm_first_n(step["acc"]), "arm", run=run)


def arm_start(sequence, now):
    global arm_steps, arm_index, arm_next_time, arm_grip_wait, arm_seq_run, arm_arrive_wait, arm_cap_wait
    arm_seq_run = new_run()
    arm_steps = arm_flatten(sequence, [])
    arm_index = 0
    arm_next_time = now
    arm_grip_wait = None
    arm_arrive_wait = None
    arm_cap_wait = None
    arm_tick(now)


def arm_grip_waiting(now):
    global arm_grip_wait
    w = arm_grip_wait
    if w is None:
        return False
    if w["n"] is not None and arm_acked_n == w["n"]:
        w["acked"] = True
    state = last_grip_state if w["acked"] else proto.GRIP_CLOSING
    if state == proto.GRIP_CLOSING and now - w["start"] < GRIP_TIMEOUT + 3.0:
        return True
    arm_grip_wait = None
    if state == proto.GRIP_GRIPPED and not gripper_closed_on_nothing(last_grip_pos):
        print(f"arm: {arm_macro_name}: gripped at {last_grip_pos}, going on")
        return False
    why = proto.GRIP_STATES.get(state, state) if w["acked"] else "the robot never took the grip"
    if state == proto.GRIP_CLOSING:
        why = "no grip result from the robot"
    elif state == proto.GRIP_GRIPPED:
        why = f"jaws met: stopped at {last_grip_pos}, within GRIP_EMPTY_MARGIN of GRIP_CLOSED {GRIP_CLOSED}"
    if not w["skip"]:
        print(f"arm: {arm_macro_name}: nothing gripped ({why}), going on to the check")
        return False
    log_event(f"arm: {arm_macro_name}: nothing gripped ({why}): rest of the sequence skipped", rr.TextLogLevel.WARN)
    arm_cancel_sequence()
    return True


def arm_arrive_waiting(now):
    """ARRIVED: True while the last pose's servos are still on their way. A stall / stop short skips the rest."""
    global arm_arrive_wait
    w = arm_arrive_wait
    if w is None:
        return False
    if any(t.get("lane") == "arm" for t in arm_queue) or arm_target is None or arm_acked_n != arm_target["n"] \
            or arm_ack_time is None or now - arm_ack_time < 0.15:
        return True   # the robot hasn't reported on the pose yet
    gripper_bit = 1 << ARM_IDS.index(GRIPPER_ID)
    gripper_stopped_short = last_arm_short & gripper_bit   # opening all the way: counts as there
    if (last_arm_stalled | last_arm_short) & w["mask"] == gripper_bit and arm_last_sent.get(GRIPPER_ID) != GRIP_OPEN:
        log_event(f"arm: {arm_macro_name}: gripper didn't open a bit: opening all the way", rr.TextLogLevel.WARN)
        arm_steps[arm_index:arm_index] = [OPEN, ARRIVED]
        arm_arrive_wait = None
        return False
    failed = (last_arm_stalled | (last_arm_short & ~gripper_stopped_short)) & w["mask"]
    if failed:
        log_event(f"arm: {arm_macro_name}: servo {mask_names(failed, ARM_IDS)} didn't get there: rest of the sequence "
                  "skipped", rr.TextLogLevel.WARN)
        arm_cancel_sequence()
        return True
    if robot_arm_moving & w["mask"]:
        if now - w["start"] < ARRIVE_TIMEOUT:
            return True
        log_event(f"arm: {arm_macro_name}: servo {mask_names(robot_arm_moving & w['mask'], ARM_IDS)} still not there "
                  f"after {ARRIVE_TIMEOUT:.0f} s: rest of the sequence skipped", rr.TextLogLevel.WARN)
        arm_cancel_sequence()
        return True
    print(f"arm: {arm_macro_name}: {global_name(last_arm_pose)} arrived")
    arm_arrive_wait = None
    return False


def arm_cap_waiting(now):
    """UNSCREW_CAP: True until the robot reports how the uncap ended. Only a stop (e-stop, or the uncapper / wrist
    given another goal) skips the rest of the sequence: lid still on just goes on, still holding the bottle."""
    global arm_cap_wait
    w = arm_cap_wait
    if w is None:
        return False
    if not w["acked"]:
        return True
    if robot_cap_state == proto.CAP_RUNNING:
        if now - w["start"] < CAP_TIMEOUT + RELEASE_TIMEOUT + 15:
            return True
        log_event(f"arm: {arm_macro_name}: no uncap result from the robot: rest of the sequence skipped",
                  rr.TextLogLevel.WARN)
        arm_cancel_sequence()
        return True
    arm_cap_wait = None
    state = proto.CAP_STATES.get(robot_cap_state, robot_cap_state)
    if robot_cap_state in (proto.CAP_LID_OFF, proto.CAP_TURNS_DONE):
        log_event(f"arm: {arm_macro_name}: uncap: {state} ({robot_cap_tries} tries), going on", rr.TextLogLevel.INFO)
        return False
    if robot_cap_state in (proto.CAP_JAMMED, proto.CAP_TIMEOUT):
        log_event(f"arm: {arm_macro_name}: LID STILL ON ({state}, {robot_cap_tries} tries): going on, still holding it",
                  rr.TextLogLevel.WARN)
        return False
    log_event(f"arm: {arm_macro_name}: uncap {state}: rest of the sequence skipped", rr.TextLogLevel.WARN)
    arm_cancel_sequence()
    return True


def arm_tick(now):
    global arm_index, arm_next_time, arm_grip_wait, arm_arrive_wait, arm_cap_wait
    while arm_index < len(arm_steps) and now >= arm_next_time and not arm_grip_waiting(now) \
            and not arm_arrive_waiting(now) and not arm_cap_waiting(now):
        step = arm_steps[arm_index]
        arm_index += 1
        if is_branch(step):
            arm_steps[arm_index:arm_index] = arm_flatten(arm_branch(step, arm_macro_name), [])
        elif isinstance(step, dict) and "shoulder_home" in step:
            arm_next_time = (now if shoulder_home_since is None else shoulder_home_since) + step["shoulder_home"]
        elif isinstance(step, dict) and "give_up" in step:
            log_event(f"arm: {arm_macro_name}: {step['give_up']}: rest of the sequence skipped", rr.TextLogLevel.WARN)
            arm_cancel_sequence()
        elif is_uncap_step(step):
            arm_cap_wait = {"start": now, "n": None, "acked": False}
            run_step(step, arm_seq_run)
        elif isinstance(step, dict) and "arrived" in step:
            pos = arm_first_n(last_arm_pose["pos"]) if last_arm_pose else []
            arm_arrive_wait = {"start": now, "mask": sum(1 << i for i, p in enumerate(pos) if p is not None)
                               | (0 if gripper_squeezing else 1 << ARM_IDS.index(GRIPPER_ID))}   # and a gripper
                                                                                                 # still opening
        elif isinstance(step, dict):
            if step.get("wait"):
                arm_grip_wait = {"n": None, "acked": False, "start": now, "skip": step.get("skip_if_empty", True)}
            run_step(step, arm_seq_run)
        else:
            arm_next_time = now + step


def gripper_closed_on_nothing(pos):
    if pos is None:
        return False
    return pos >= GRIP_CLOSED - GRIP_EMPTY_MARGIN if GRIP_CLOSED > GRIP_OPEN else pos <= GRIP_CLOSED + GRIP_EMPTY_MARGIN


def gripper_holds_slim_block():
    if last_grip_pos is None or gripper_closed_on_nothing(last_grip_pos):
        return False
    closes_up = GRIP_CLOSED > GRIP_OPEN
    return last_grip_pos >= SLIM_BLOCK_POS if closes_up else last_grip_pos <= SLIM_BLOCK_POS


def global_name(value, fallback="?"):
    return next((k for k, v in globals().items() if k.isupper() and v is value), fallback)


def arm_branch(step, macro_name):
    if step["if"] == "slim":
        yes = gripper_holds_slim_block()
        if yes and same_button_presses > SLIM_IGNORED_AFTER:
            yes = False
            log_event(f"{macro_name}: reads as a slim block, but pressed {same_button_presses} times in a row: "
                      "treating it as not slim", rr.TextLogLevel.WARN)
        where = "gripper moved since its last grip" if last_grip_pos is None else f"last grip stopped at {last_grip_pos}"
        print(f"{macro_name}: {'slim block' if yes else 'not a slim block'} ({where}, SLIM_BLOCK_POS {SLIM_BLOCK_POS})")
    elif step["if"] == "grip_between":
        yes = last_grip_state == proto.GRIP_GRIPPED and last_grip_pos is not None \
            and step["lo"] <= last_grip_pos <= step["hi"] and not gripper_closed_on_nothing(last_grip_pos)
        where = "no grip stop" if last_grip_pos is None else f"stopped at {last_grip_pos}"
        print(f"{macro_name}: grip {'is' if yes else 'is not'} between {step['lo']} and {step['hi']} ({where})")
    elif step["if"] == "gripping":
        yes = gripper_squeezing
        print(f"{macro_name}: last gripper command was {'a grip' if yes else 'an open (RB to grip first)'}")
    elif step["if"] == "running":
        yes = arm_was_running_at_press
        print(f"{macro_name}: {'a sequence was running: stopped it' if yes else 'nothing was running'}")
    elif step["if"] == "alternate":
        if step["last"] is not None:
            yes = step["last"] == "otherwise"
        else:
            far = []
            for side in (step["then"], step["otherwise"]):
                targets = {sid: p for s in arm_flatten(side, []) if isinstance(s, dict) and "pos" in s
                           for sid, p in zip(ARM_IDS, arm_first_n(s["pos"])) if isinstance(p, int)}
                far.append(sum(abs(p - arm_last_sent[sid]) for sid, p in targets.items() if sid in arm_last_sent))
            yes = far[0] >= far[1]
        step["last"] = "then" if yes else "otherwise"
        print(f"{macro_name}: alternate -> {global_name(step['then'] if yes else step['otherwise'])}")
    else:
        poses = step["pose"] if isinstance(step["pose"], list) else [step["pose"]]
        yes = any(last_arm_pose is p for p in poses)
        print(f"{macro_name}: last pose {global_name(last_arm_pose, 'none yet')}"
              f" {'is' if yes else 'is not'} {' / '.join(global_name(p) for p in poses)}")
    return step["then"] if yes else step["otherwise"]


def arm_cancel_sequence():
    global arm_steps, arm_index, arm_grip_wait, arm_arrive_wait, arm_cap_wait
    arm_steps = []
    arm_index = 0
    arm_grip_wait = None
    arm_arrive_wait = None
    arm_cap_wait = None


def arm_sequence_running():
    return (arm_index < len(arm_steps) or arm_grip_wait is not None or arm_arrive_wait is not None
            or arm_cap_wait is not None or robot_cap_state == proto.CAP_RUNNING
            or any(t.get("run") == arm_seq_run for t in arm_queue))


def arm_interrupt():
    """A new press: stop the running sequence, drop every target still waiting to be sent, and stop the robot's
    unscrew (the uncapper stops, the wrist holds where it is, the gripper keeps its grip until told otherwise)."""
    global arm_was_running_at_press
    arm_was_running_at_press = arm_sequence_running()
    unscrewing = arm_cap_wait is not None or robot_cap_state == proto.CAP_RUNNING
    if arm_was_running_at_press:
        print(f"arm: {arm_macro_name} stopped by a new press")
    arm_cancel_sequence()
    arm_queue.clear()
    if unscrewing:
        arm_queue_target({"stop": 1, "mask": (1 << ARM_IDS.index(WRIST_DOWN_ID)) | (1 << ARM_IDS.index(UNCAPPER_ID)),
                          "lane": "stop", "run": new_run()})


def rumble():
    """Short controller vibration (RUMBLE for RUMBLE_TIME), stopped by rumble_tick."""
    global rumble_until
    if RUMBLE <= 0:
        return
    level = round(min(RUMBLE, 1.0) * 65535)
    try:
        set_vibration(0, level, level)
    except Exception:
        return
    rumble_until = time.time() + RUMBLE_TIME


def rumble_tick(now):
    global rumble_until
    if rumble_until is not None and now >= rumble_until:
        rumble_until = None
        try:
            set_vibration(0, 0, 0)
        except Exception:
            pass


def arm_estop():
    global manual_wait_sticks, manual_wait_triggers
    rumble()
    manual_wanted.clear()
    manual_moving.clear()
    manual_wait_triggers = True
    if manual_mode:
        manual_wait_sticks = True
    arm_cancel_sequence()
    arm_queue.clear()
    spin_stop_on_press.clear()   # the robot's freeze stops spins too
    arm_send({"stop": 1, "mask": 0})


def count_press(name):
    global last_macro_button, same_button_presses
    same_button_presses = same_button_presses + 1 if name is not None and name == last_macro_button else 1
    last_macro_button = name


def arm_run_macro(name, macro, now):
    global arm_macro_name
    count_press(name)
    macro_name = global_name(macro, name)
    while is_branch(macro):   # a button decides when it is pressed
        macro = arm_branch(macro, macro_name)
    if macro == []:
        return
    if is_spin_step(macro):
        print(f"spin: {name} -> {macro_name}")
        run_step(macro, new_run())
        return
    if is_gripper_step(macro):
        print(f"gripper: {name} -> {macro_name}")
        run_step(macro, new_run())
    else:
        print(f"arm: {name} -> {macro_name}")
        arm_macro_name = macro_name
        arm_start(macro, now)


def manual_toggle():
    """Both sticks clicked. In: stop what is running and hold the joints, the gripper keeps its grip. Out: hold."""
    global manual_mode, manual_wait_sticks, manual_wait_triggers, manual_last_joint, manual_shoulder_turned, last_arm_pose
    manual_mode = not manual_mode
    count_press(None)
    manual_wait_sticks = manual_wait_triggers = True
    manual_wanted.clear()
    if manual_mode:
        manual_last_joint = None
        manual_shoulder_turned = False
        arm_interrupt()
        spin_stop_on_press.clear()   # the hold below stops spins too
        if not arm_estopped:
            arm_queue_target({"stop": 1, "mask": sum(1 << i for i, sid in enumerate(ARM_IDS) if sid != GRIPPER_ID),
                              "lane": "stop", "run": new_run()})
        log_event("MANUAL MODE: sticks move the arm, driving is locked (click both sticks to leave)", rr.TextLogLevel.INFO)
        return
    manual_send({})
    if manual_shoulder_turned:
        last_arm_pose = None
        remembers = "shoulder was turned: last pose forgotten"
    else:
        remembers = f"last pose is still {global_name(last_arm_pose, 'none yet')}"
    log_event(f"manual mode off, {remembers}. Driving is back once the sticks are centred", rr.TextLogLevel.INFO)


def manual_stick(x, y, joints):
    """One stick -> {servo id: direction} for the axis pushed harder, {} if it isn't pushed far enough."""
    push = dict(zip(joints, (x, y)))
    harder = max(joints, key=lambda sid: abs(push[sid]))
    held = next((sid for sid in joints if sid in manual_wanted), None)
    if held is not None and abs(push[held]) >= MANUAL_STICK_RELEASED and abs(push[harder]) - abs(push[held]) < 0.2:
        harder = held   # near the diagonal: stay on the joint it was moving
    elif abs(push[harder]) < MANUAL_STICK_PRESSED:
        return {}
    return {harder: MANUAL_DIRECTION[harder] if push[harder] > 0 else -MANUAL_DIRECTION[harder]}


def manual_triggers(left_trigger, right_trigger):
    """Left opens, right closes; both = stop."""
    global manual_wait_triggers
    closing = MANUAL_DIRECTION[GRIPPER_ID]
    if max(left_trigger, right_trigger) < TRIGGER_RELEASED:
        manual_wait_triggers = False
    if manual_wait_triggers:
        return {}
    held = [direction for value, direction in ((left_trigger, -closing), (right_trigger, closing))
            if value >= (TRIGGER_RELEASED if manual_wanted.get(GRIPPER_ID) == direction else TRIGGER_PRESSED)]
    return {GRIPPER_ID: held[0]} if len(held) == 1 else {}


def manual_gripper_macro(step):
    """Bumper: OPEN / GRIP take the gripper over from the triggers until those are let go."""
    global manual_wait_triggers, manual_last_joint
    manual_wait_triggers = True
    manual_moving.pop(GRIPPER_ID, None)   # no stop for it later: that would end the squeeze
    if manual_last_joint == GRIPPER_ID:
        manual_last_joint = None
    run_step(step, new_run())


def manual_nudge(direction):
    global gripper_squeezing
    sid = manual_last_joint
    if sid is None:
        print("manual: nothing to nudge, move a joint with a stick or trigger first")
        return
    if sid in manual_moving:
        return
    if sid == GRIPPER_ID:
        gripper_squeezing = False
    amount = by(direction * MANUAL_DIRECTION[sid] * MANUAL_NUDGE)
    print(f"manual: nudge {MANUAL_NAMES[sid]} {amount}")
    arm_set_target([amount if s == sid else None for s in ARM_IDS], [MANUAL_SPEED[sid]] * len(ARM_IDS),
                   [MANUAL_ACC] * len(ARM_IDS), "manual nudge", run=new_run())


def manual_send(wanted):
    """Tell the robot what changed since manual_moving. A stop goes out at once; a start waits its turn."""
    waiting = arm_target is not None and arm_acked_n != arm_target["n"]
    stop = [sid for sid in manual_moving if sid not in wanted]
    if stop:
        if waiting and not arm_target.get("manual"):
            return
        mask = sum(1 << ARM_IDS.index(sid) for sid in stop)
        if waiting:   # it replaces a manual target the robot may not have: keep its stops, send its starts again
            mask |= arm_target.get("mask", 0)
            for sid, p in zip(ARM_IDS, arm_target.get("p", [])):
                if p is not None and sid in manual_moving:
                    manual_moving[sid] = 0   # maybe moving, maybe not: still needs its start again, or a stop
        for sid in stop:
            manual_moving.pop(sid, None)
        arm_send({"stop": 1, "mask": mask, "lane": "manual", "manual": True})
        return
    start = {sid: direction for sid, direction in wanted.items() if manual_moving.get(sid) != direction}
    if not start or waiting or arm_queue:
        return
    goals = {sid: MANUAL_RANGE[sid][1 if direction > 0 else 0] for sid, direction in start.items()}
    arm_send({"p": [goals.get(sid) for sid in ARM_IDS],
              "s": [MANUAL_SPEED[sid] if sid in goals else 0 for sid in ARM_IDS],
              "a": [MANUAL_ACC if sid in goals else 0 for sid in ARM_IDS],
              "grip": False, "lane": "manual", "manual": True})
    manual_moving.update(start)


def manual_inputs(pressed, sticks, left_trigger, right_trigger):
    global manual_wanted, manual_last_joint, manual_shoulder_turned, gripper_squeezing
    if pressed["LEFT_SHOULDER"]:
        manual_gripper_macro(OPEN)
    elif pressed["RIGHT_SHOULDER"]:
        manual_gripper_macro(GRIP)
    wanted = manual_triggers(left_trigger, right_trigger)
    if not manual_wait_sticks:
        for (x, y), joints in zip(sticks, MANUAL_STICK_JOINTS.values()):
            wanted.update(manual_stick(x, y, joints))
    for sid in wanted:
        if sid not in manual_wanted:
            manual_last_joint = sid
            print(f"manual: {MANUAL_NAMES[sid]} (dpad left / right nudges it)")
    if SHOULDER_ID in wanted:
        manual_shoulder_turned = True
    if GRIPPER_ID in wanted:
        gripper_squeezing = False
    manual_wanted = wanted
    manual_send(wanted)
    for name, direction in MANUAL_NUDGE_BUTTONS.items():
        if pressed[name]:
            manual_nudge(direction)


def arm_inputs(buttons, left_trigger, right_trigger, sticks, now):
    global arm_estop_held, arm_estopped, manual_chord_held, manual_wait_sticks
    pressed = {name: buttons[name] and not arm_prev_buttons.get(name, False) for name in buttons}
    for name in MANUAL_MODE_BUTTONS:   # on release, unless both were clicked
        pressed[name] = arm_prev_buttons.get(name, False) and not buttons[name] and not manual_chord_held
    arm_prev_buttons.update(buttons)
    for name, value in zip(TRIGGERS, (left_trigger, right_trigger)):
        pressed[name] = trigger_armed[name] and value >= TRIGGER_PRESSED
        if pressed[name]:
            trigger_armed[name] = False
        elif value < TRIGGER_RELEASED:
            trigger_armed[name] = True

    if all(abs(axis) <= STICK_CENTRED for stick in sticks for axis in stick):
        manual_wait_sticks = False
    if all(buttons[name] for name in MANUAL_MODE_BUTTONS):
        if not manual_chord_held:
            manual_chord_held = True
            manual_toggle()
    elif not any(buttons[name] for name in MANUAL_MODE_BUTTONS):
        manual_chord_held = False

    if buttons[ARM_ESTOP_BUTTON]:
        if not arm_estop_held:
            arm_estop()
        arm_estop_held = True
        arm_estopped = True
        return
    arm_estop_held = False
    if arm_estopped:
        if not buttons[ARM_ESTOP_CLEAR_BUTTON]:
            return
        arm_estopped = False
        print("arm: e-stop cleared, controls active again")

    if manual_mode:
        manual_inputs(pressed, sticks, left_trigger, right_trigger)
        return
    manual_send({})   # a stop still owed from manual mode goes before any macro

    if not any(pressed[name] for name in BUTTON_MACROS):
        return
    arm_interrupt()
    if spin_stop_on_press:
        for sid in list(spin_stop_on_press):
            run_step(stop_spin(sid), new_run())
    for name, macro in BUTTON_MACROS.items():
        if pressed[name]:
            arm_run_macro(name, macro, now)


arm_check_config()
manual_check_config()
arm_check_packet_size()
print("START: the robot reads these now and counts them as HOME: "
      + ", ".join(f"servo {sid} = {home}" for sid, home in START_RELATIVE.items()) + " (wrist in the ROTATE_GRIPPER_1 orientation)")
arm_check_macros()


def fmt_watts(v):
    return f"{v:+.0f} W"


def motor_power_summary(i, why):
    """One log line: the worst moments of motor i over the last MOTOR_POWER_HISTORY windows."""
    hist = [h for h in motor_power_history[i] if h[1]["power_replies"] or h[1]["iq_replies"]]
    name = MOTOR_NAMES[i]
    if not hist:
        return (f"{name} {why}: no power / Iq data from the robot in the last {MOTOR_POWER_HISTORY * 0.05:.0f} s "
                "(robot_slave not flashed, or the ODrive doesn't answer Get_Powers / Get_Iq)")
    now = hist[-1][0]
    pw = [h for h in hist if h[1]["power_replies"]]
    iq = [h for h in hist if h[1]["iq_replies"]]
    parts = []
    if pw:
        t, w, vel = min(pw, key=lambda h: h[1]["mech_min"])
        parts.append(f"lowest mech {fmt_watts(w['mech_min'])} with elec {fmt_watts(w['elec_at_mech_min'])} "
                     f"({now - t:.2f} s before; vel cmd {w['vel_cmd']:+.2f}, est {vel:+.2f} turn/s)")
        t, w, vel = max(pw, key=lambda h: h[1]["elec_max"])
        parts.append(f"highest elec {fmt_watts(w['elec_max'])} with mech {fmt_watts(w['mech_at_elec_max'])} "
                     f"({now - t:.2f} s before)")
    if iq:
        t, w, vel = max(iq, key=lambda h: abs(h[1]["iq_max"]))
        parts.append(f"peak Iq {w['iq_max']:+.1f} A (setpoint {w['iq_set_at_iq_max']:+.1f} A, {now - t:.2f} s before; "
                     f"vel cmd {w['vel_cmd']:+.2f}, est {vel:+.2f} turn/s)")
    thr = [f"{label} {d[name]}" for label, d in (("elec thr", SPINOUT_ELECTRICAL_POWER_THRESHOLD),
                                                 ("mech thr", SPINOUT_MECHANICAL_POWER_THRESHOLD),
                                                 ("hard max", CURRENT_HARD_MAX)) if d[name] is not None]
    return (f"{name} {why}, last {now - hist[0][0] + 0.05:.1f} s: " + "; ".join(parts)
            + (f" [{', '.join(thr)}]" if thr else ""))


def log_motor_power(windows):
    """MOTOR_PWR record: plot each motor's power / Iq peaks, warn in the spinout zone, summarise new faults."""
    global motor_power_first_time, motor_power_silence_warned
    now = time.time()
    if motor_power_first_time is None:
        motor_power_first_time = now
    for i, (name, w) in enumerate(zip(MOTOR_NAMES, windows)):
        hist = motor_power_history[i]
        hist.append((now, w, last_motor_vel[i]))
        del hist[:-MOTOR_POWER_HISTORY]
        rr.log(f"robot/motors/{name}-cmd", rr.Scalars(w["vel_cmd"]))
        base = f"robot/motors/{name}"
        if w["power_replies"]:
            motor_power_seen[i] = True
            rr.log(f"{base}/power/elec_max", rr.Scalars(w["elec_max"]))
            rr.log(f"{base}/power/mech_at_elec_max", rr.Scalars(w["mech_at_elec_max"]))
            rr.log(f"{base}/power/mech_min", rr.Scalars(w["mech_min"]))
            rr.log(f"{base}/power/elec_at_mech_min", rr.Scalars(w["elec_at_mech_min"]))
        if w["iq_replies"]:
            motor_power_seen[i] = True
            rr.log(f"{base}/iq/measured_peak", rr.Scalars(w["iq_max"]))
            rr.log(f"{base}/iq/setpoint_at_peak", rr.Scalars(w["iq_set_at_iq_max"]))
        for path, d in (("power/elec_threshold", SPINOUT_ELECTRICAL_POWER_THRESHOLD),
                        ("power/mech_threshold", SPINOUT_MECHANICAL_POWER_THRESHOLD),
                        ("iq/soft_max", CURRENT_SOFT_MAX), ("iq/hard_max", CURRENT_HARD_MAX)):
            if d[name] is not None:
                rr.log(f"{base}/{path}", rr.Scalars(d[name]))
                if path.startswith("iq/"):
                    rr.log(f"{base}/{path}_neg", rr.Scalars(-d[name]))
        e_thr, m_thr = SPINOUT_ELECTRICAL_POWER_THRESHOLD[name], SPINOUT_MECHANICAL_POWER_THRESHOLD[name]
        in_zone = (w["power_replies"] and e_thr is not None and m_thr is not None
                   and w["mech_min"] < m_thr and w["elec_at_mech_min"] > e_thr)
        hard = CURRENT_HARD_MAX[name]
        over_current = w["iq_replies"] and hard is not None and abs(w["iq_max"]) > hard
        if (in_zone or over_current) and now - motor_power_last_warn[i] >= SPINOUT_ZONE_WARN_EVERY:
            motor_power_last_warn[i] = now
            what = []
            if in_zone:
                what.append(f"spinout zone: mech {fmt_watts(w['mech_min'])} < {m_thr} while elec "
                            f"{fmt_watts(w['elec_at_mech_min'])} > {e_thr}")
            if over_current:
                what.append(f"Iq {w['iq_max']:+.1f} A over current_hard_max {hard}")
            log_event(f"{name}: " + "; ".join(what) + f" (vel cmd {w['vel_cmd']:+.2f}, est {last_motor_vel[i]:+.2f})",
                      rr.TextLogLevel.WARN)
        if motor_power_fault_pending[i]:
            log_event(motor_power_summary(i, motor_power_fault_pending[i]), rr.TextLogLevel.ERROR)
            motor_power_fault_pending[i] = None
    if not motor_power_silence_warned and now - motor_power_first_time > 3 and not all(motor_power_seen):
        motor_power_silence_warned = True
        silent = [n for n, seen in zip(MOTOR_NAMES, motor_power_seen) if not seen]
        log_event(f"no Get_Powers / Get_Iq replies from {', '.join(silent)}: their power / Iq plots stay empty "
                  "(ODrive off, or its firmware doesn't answer these requests)", rr.TextLogLevel.WARN)


def drawController():
    rr.log("robot/cmd/gate", rr.Ellipses2D(centers=[(0, 0), (20,-20)], half_sizes=[(MAX_TRANS_SPEED, MAX_TRANS_SPEED), (MAX_ROT_SPEED*3, MAX_ROT_SPEED*3)]), static=True)

def rrRobotLogs(robotTelemetry):
    rr.log("robot/motors/TRodrv1-speed", rr.Scalars(robotTelemetry["odrv1-speed"]))
    rr.log("robot/motors/TLodrv2-speed", rr.Scalars(robotTelemetry["odrv2-speed"]))
    rr.log("robot/motors/BLodrv3-speed", rr.Scalars(robotTelemetry["odrv3-speed"]))
    rr.log("robot/motors/BRodrv4-speed", rr.Scalars(robotTelemetry["odrv4-speed"]))

    errors = robotTelemetry.get("err", [0, 0, 0, 0])
    states = robotTelemetry.get("state", [0, 0, 0, 0])
    for i in range(4):
        last_motor_vel[i] = robotTelemetry[f"odrv{i + 1}-speed"]
        new_faults = errors[i] & ~lastErrors[i] & MOTOR_FAULT_BITS
        if new_faults:
            motor_power_fault_pending[i] = ", ".join(ODRIVE_ERRORS[f] for f in ODRIVE_ERRORS if new_faults & f)
        rr.log("robot/errors/" + MOTOR_NAMES[i], rr.Scalars(errors[i]))
        rr.log("robot/states/" + MOTOR_NAMES[i], rr.Scalars(states[i]))

        if errors[i] != lastErrors[i]:
            lastErrors[i] = errors[i]
            if errors[i] == 0:
                print(f"{MOTOR_NAMES[i]}: errors cleared")
                rr.log("logs", rr.TextLog(f"{MOTOR_NAMES[i]}: errors cleared", level=rr.TextLogLevel.INFO))
            else:
                names = []
                for flag in ODRIVE_ERRORS:
                    if errors[i] & flag:
                        names.append(ODRIVE_ERRORS[flag])
                message = f"{MOTOR_NAMES[i]}: {hex(errors[i])} " + ", ".join(names)
                print(message)
                rr.log("logs", rr.TextLog(message, level=rr.TextLogLevel.ERROR))

    headings = robotTelemetry.get("hdg", [0, 0, 0])
    rr.log("robot/heading/target", rr.Scalars(headings[0]))
    rr.log("robot/heading/yaw", rr.Scalars(headings[1]))
    rr.log("robot/heading/correction", rr.Scalars(headings[2]))


def get_controller_payload(controller_index=0):
    try:
        state = get_state(controller_index)
    except XInputNotConnectedError:
        return -1

    buttons  = get_button_values(state)
    triggers = get_trigger_values(state)
    thumbs   = get_thumb_values(state)

    leftX = thumbs[0][0] if abs(thumbs[0][0]) > 0.08 else 0
    leftY = thumbs[0][1] if abs(thumbs[0][1]) > 0.08 else 0
    rightY = thumbs[1][0] if abs(thumbs[1][0]) > 0.08 else 0

    transVel = round(directionalTrig(leftX, leftY, 45)[0] * MAX_TRANS_SPEED, 3)
    transAngle = round(directionalTrig(leftX, leftY, 45)[1] + (0 if SIM else math.radians(DRIVE_FRONT_OFFSET)), 3)
    cmdRot = round(rightY * MAX_ROT_SPEED, 3)

    # the slave always subtracts the yaw, so robot-relative adds it back
    global robot_relative, drive_mode_prev
    if buttons[DRIVE_MODE_BUTTON] and not drive_mode_prev:
        robot_relative = not robot_relative
        msg = "drive: ROBOT-RELATIVE (stick up = arm side)" if robot_relative else "drive: FIELD-ORIENTED"
        print(msg)
        rr.log("logs", rr.TextLog(msg, level=rr.TextLogLevel.INFO))
    drive_mode_prev = buttons[DRIVE_MODE_BUTTON]
    if robot_relative and transVel:
        transAngle = round(transAngle + math.radians(robot_yaw), 3)

    rr.log("robot/cmd", rr.Transform3D(rotation=rr.RotationAxisAngle(axis=[1, 0, 0], angle=rr.Angle(rad=math.pi)),))
    rr.log("robot/cmd/transVel", rr.Points2D([[leftX * MAX_TRANS_SPEED, leftY * MAX_TRANS_SPEED]], radii=MAX_TRANS_SPEED * 0.4))
    rr.log("robot/cmd/cmdRot", rr.Points2D([cmdRot*MAX_ROT_SPEED+20,-20],radii=MAX_ROT_SPEED * 0.4 * 2))  
    if PRINT_COMMANDS:
        rr.log("logs", rr.TextLog(f"TransAngle: {transAngle}",level=rr.TextLogLevel.INFO))
        print()
        print(f"normalised: {transVel}")
        print(f"angle: {transAngle}")
        print(f"rot vel is: {cmdRot}")
        print(f"expected vel: {transVel * math.sin(transAngle) if (math.sin(transAngle) != 0) else transVel}")

    button_bits = 0
    for i, name in enumerate(BUTTON_ORDER):
        if buttons[name]:
            button_bits |= 1 << i

    global zero_yaw_held
    if buttons[ZERO_YAW_BUTTON] and not zero_yaw_held:
        rumble()
    zero_yaw_held = buttons[ZERO_YAW_BUTTON]

    now = time.time()
    rumble_tick(now)
    arm_inputs(buttons, triggers[0], triggers[1], thumbs, now)
    if manual_mode or manual_wait_sticks:
        transVel = cmdRot = 0
    arm_tick(now)
    arm_send_queued()

    return build_packet(now, transVel, transAngle, cmdRot, button_bits,
                        buttons[ZERO_YAW_BUTTON], buttons[CLEAR_ERRORS_BUTTON])


def build_packet(now, transVel, transAngle, cmdRot, button_bits, zero_yaw, clear_errors):
    global tx_seq, arm_config_time
    records = [proto.cmd_record(transVel, transAngle, cmdRot, button_bits, zero_yaw, clear_errors)]
    if arm_target is not None and arm_acked_n != arm_target["n"]:
        records.append(arm_target_record())
    if now - arm_config_time >= ARM_CONFIG_PERIOD:
        records.append(arm_config_record())
        arm_config_time = now
    pkt = proto.encode_packet(tx_seq, records)
    tx_seq = (tx_seq + 1) & 0xFF
    return proto.frame(pkt)


def directionalTrig(x, y, baseAngle):
    hypotenuse = (x**2 + y**2)**0.5
    try:
        angle = math.acos(y / hypotenuse)
    except:
        angle = 0
    if x < 0:
        angle *=-1
    return (hypotenuse,angle+math.radians(baseAngle))

drawController()

def serial_loop():
    global controllerConnected, arm_config_time
    ser = None
    while not stop_event.is_set():
        currentTime = time.time()
        rr.set_time("my_timeline", duration=currentTime - startTime)
        if PRINT_COMMANDS:
            print(f"time: {currentTime - startTime}")

        if ser is None or not ser.is_open:
            try:
                ser = open_link()
                print(f"Connected to the simulator at {SIM_URL}" if SIM else f"Connected to {SERIAL_PORT} @ {BAUD_RATE} baud")
                arm_config_time = 0.0
            except serial.SerialException as e:
                print(f"Serial error: {e}, retry in 2s")
                time.sleep(2)
                continue

        try:
            payload = get_controller_payload(0)
            if payload != -1:
                ser.write(payload)
                if not controllerConnected:
                    controllerConnected = True

            else:
                print("No controller detected")
                controllerConnected = False
        except serial.SerialException as e:
            print(f"Write error: {e}  (USB dropped? reconnecting)")
            try:
                ser.close()
            except Exception:
                pass
            ser = None
            time.sleep(0.5)
            continue

        try:
            read_robot_messages(ser)
            check_telem_lost()
        except (serial.SerialException, OSError) as e:
            print(f"Read error: {e}  (USB dropped? reconnecting)")
            ser = None
            continue

        time.sleep(max(0, currentTime + POLL_RATE - time.time()))

    if ser and ser.is_open:
        ser.close()


IMU_ERR_NAMES = {0: "ok", 2: "address NACK", 4: "NACK", 5: "timeout / stuck bus", 6: "short read"}
last_imu_err = 0
CAN_STATE_NAMES = {0: "stopped", 1: "running", 2: "BUS-OFF", 3: "recovering"}
last_can = None
last_grip_state = None
last_grip_pos = None       # None = the gripper moved since its last grip
last_arm_pose = None       # last arm-lane pose sent (for if_last_pose)
last_arm_missing = None
last_odrv_silent = None
last_arm_stalled = 0
last_arm_short = 0
first_telem_time = None
ARM_CHECK_SETTLE = 2.0     # seconds after the first telemetry before servo reports start: the robot uses its
                           # fallback IDs until our ARM_CFG arrives, so the bit order is ours only after that
last_uptime_ms = None
last_telem_time = None
telem_lost = False
telem_size_warned = False
TELEM_LOST_AFTER = 1.0    # seconds without telemetry before it is reported (the ODrive watchdog is 1 s too)


def log_can(d):
    global last_can
    rr.log("robot/can/state", rr.Scalars(d["canState"]))
    rr.log("robot/can/bus_offs", rr.Scalars(d["canBusOffs"]))
    rr.log("robot/can/tx_err", rr.Scalars(d["canTxErr"]))
    rr.log("robot/can/rx_err", rr.Scalars(d["canRxErr"]))
    rr.log("robot/can/bus_err", rr.Scalars(d["canBusErr"]))
    no_ack = d["canTxErr"] >= 128   # error passive: usually nobody ACKs
    now = (d["canState"], d["canBusOffs"], no_ack)
    if last_can is not None and now != last_can:
        bad = d["canState"] != 1 or d["canBusOffs"] != last_can[1] or no_ack
        msg = (f"CAN {CAN_STATE_NAMES.get(d['canState'], d['canState'])}: bus-offs {d['canBusOffs']}, "
               f"tx_err {d['canTxErr']}, rx_err {d['canRxErr']}, bus_err {d['canBusErr']}"
               + (" - robot's CAN frames are failing (ODrives off, or CAN wiring / GND)" if no_ack else ""))
        print(msg)
        rr.log("logs", rr.TextLog(msg, level=rr.TextLogLevel.WARN if bad else rr.TextLogLevel.INFO))
    last_can = now


def log_grip(d):
    global last_grip_state, last_grip_pos
    if d["gripPos"] is not None and GRIPPER_ID in START_RELATIVE:
        d["gripPos"] += START_RELATIVE[GRIPPER_ID]   # the robot sends it from the start: back to pose numbers
    rr.log("robot/grip/load", rr.Scalars(d["gripLoad"]))
    rr.log("robot/grip/state", rr.Scalars(d["gripState"]))
    if d["gripPos"] is not None:
        rr.log("robot/grip/pos", rr.Scalars(d["gripPos"]))
    last_grip_pos = d["gripPos"]
    if d["gripState"] != last_grip_state:
        if last_grip_state is not None:
            stop = "" if d["gripPos"] is None else f", stopped at {d['gripPos']}"
            if d["gripState"] == proto.GRIP_GRIPPED and gripper_closed_on_nothing(d["gripPos"]):
                stop += ": jaws met, nothing in it"
            msg = f"gripper: {proto.GRIP_STATES.get(d['gripState'], d['gripState'])} (load {d['gripLoad']}{stop})"
            print(msg)
            rr.log("logs", rr.TextLog(msg, level=rr.TextLogLevel.INFO))
        last_grip_state = d["gripState"]


def log_event(msg, level):
    print(msg)
    rr.log("logs", rr.TextLog(msg, level=level))


def mask_names(mask, names):
    return ", ".join(str(n) for i, n in enumerate(names) if mask >> i & 1)


def log_arm_servos(d):
    global last_arm_missing
    if time.time() - first_telem_time < ARM_CHECK_SETTLE:
        return
    mask = d["armMissing"]
    rr.log("robot/arm/missing", rr.Scalars(mask))
    if mask == last_arm_missing:
        return
    answering = mask_names(~mask & ((1 << len(ARM_IDS)) - 1), ARM_IDS)
    if mask:
        log_event(f"ARM SERVOS NOT ANSWERING: id {mask_names(mask, ARM_IDS)} (check BusLinker wiring / power / IDs)"
                  + (f"; answering: {answering}" if answering else "; NONE answer"), rr.TextLogLevel.WARN)
    else:
        log_event(f"BusLinker ok: all arm servos answering (id {answering})", rr.TextLogLevel.INFO)
    last_arm_missing = mask


def log_arm_stall(d):
    global last_arm_stalled, last_arm_short, shoulder_home_since
    rr.log("robot/arm/stalled", rr.Scalars(d["armStalled"]))
    rr.log("robot/arm/short", rr.Scalars(d["armShort"]))
    new = d["armStalled"] & ~last_arm_stalled
    if new:
        log_event(f"ARM SERVO STALLED: id {mask_names(new, ARM_IDS)} strained without moving: TORQUE CUT, limp until "
                  "its next pose (blocked? pose out of reach? too heavy?)", rr.TextLogLevel.ERROR)
    short = d["armShort"] & ~last_arm_short
    if short:
        log_event(f"arm servo id {mask_names(short, ARM_IDS)} stopped short of its goal with low load "
                  "(angle limit / blocked?), still holding", rr.TextLogLevel.WARN)
    if d["armStalled"] >> ARM_IDS.index(SHOULDER_ID) & 1:   # limp: it may not be home any more
        shoulder_home_since = None
    last_arm_stalled, last_arm_short = d["armStalled"], d["armShort"]


def log_odrv_silent(d):
    global last_odrv_silent
    mask = d["odrvSilent"]
    rr.log("robot/can/odrv_silent", rr.Scalars(mask))
    if mask == last_odrv_silent:
        return
    if mask:
        log_event(f"NO HEARTBEAT from {mask_names(mask, MOTOR_NAMES)} for over 1 s (ODrive off, or CAN wiring): "
                  "their state / speed shown is stale", rr.TextLogLevel.ERROR)
    elif last_odrv_silent is not None:
        log_event("all ODrive heartbeats back", rr.TextLogLevel.INFO)
    last_odrv_silent = mask


def log_robot_boot(d):
    global last_uptime_ms, last_telem_time, telem_lost, first_telem_time
    now = time.time()
    if last_uptime_ms is not None and d["uptimeMs"] < last_uptime_ms:
        first_telem_time = now   # fallback arm IDs again until our ARM_CFG arrives
    reason = proto.RESET_REASONS.get(d["resetReason"], d["resetReason"])
    if last_uptime_ms is None:
        log_event(f"robot up {d['uptimeMs'] / 1000:.1f} s, last reset: {reason}", rr.TextLogLevel.INFO)
    elif d["uptimeMs"] < last_uptime_ms:
        log_event(f"ROBOT REBOOTED: {reason} (the ODrives' watchdog expires while it restarts)", rr.TextLogLevel.ERROR)
    if telem_lost:
        log_event(f"robot telemetry back after {now - last_telem_time:.1f} s", rr.TextLogLevel.WARN)
        telem_lost = False
    last_uptime_ms = d["uptimeMs"]
    last_telem_time = now


def check_telem_lost():
    global telem_lost
    if last_telem_time is not None and not telem_lost and time.time() - last_telem_time > TELEM_LOST_AFTER:
        telem_lost = True
        log_event(f"NO TELEMETRY from the robot for {TELEM_LOST_AFTER:.0f} s (reset, frozen, or radio link down)",
                  rr.TextLogLevel.ERROR)


def read_robot_messages(ser):
    global arm_acked_n, last_imu_err, last_can, telem_size_warned, first_telem_time, robot_yaw
    global robot_arm_moving, arm_ack_time, robot_cap_state, robot_cap_tries
    n = ser.in_waiting
    if not n:
        return
    bad_before = frame_reader.bad
    for pkt in frame_reader.feed(ser.read(n)):
        try:
            _seq, records = proto.decode_packet(pkt)
        except ValueError as e:
            print(f"[master] bad packet: {e}")
            continue
        for rtype, payload in records:
            if rtype == proto.TELEM and len(payload) == proto.TELEM_FMT.size:
                robotDict = proto.decode_telem(payload)
                arm_acked_n = robotDict["armAckN"]
                robot_arm_moving = robotDict["armMoving"]
                robot_cap_state, robot_cap_tries = robotDict["capState"], robotDict["capTries"]
                if arm_cap_wait is not None and arm_cap_wait["n"] == arm_acked_n:
                    arm_cap_wait["acked"] = True
                rr.log("robot/arm/cap_state", rr.Scalars(robot_cap_state))
                if arm_ack_time is None and arm_target is not None and arm_acked_n == arm_target["n"]:
                    arm_ack_time = time.time()
                robot_yaw = robotDict["hdg"][1]
                if PRINT_TELEMETRY:
                    print(robotDict["odrv1-speed"])
                rrRobotLogs(robotDict)
                rr.log("robot/imu/i2c_err", rr.Scalars(robotDict["imuErr"]))
                if robotDict["imuErr"] != last_imu_err:
                    last_imu_err = robotDict["imuErr"]
                    msg = (f"IMU I2C: {IMU_ERR_NAMES.get(last_imu_err, last_imu_err)}: NO YAW, robot-oriented drive and no "
                           "heading hold until it answers (check navX power / SDA 22 / SCL 23)" if last_imu_err
                           else "IMU I2C: ok, yaw back")
                    print(msg)
                    rr.log("logs", rr.TextLog(msg, level=rr.TextLogLevel.WARN if last_imu_err else rr.TextLogLevel.INFO))
                if first_telem_time is None:
                    first_telem_time = time.time()
                log_robot_boot(robotDict)
                log_can(robotDict)
                log_odrv_silent(robotDict)
                log_grip(robotDict)
                log_arm_servos(robotDict)
                log_arm_stall(robotDict)
            elif rtype == proto.MOTOR_PWR and len(payload) == proto.MOTOR_PWR_FMT.size:
                log_motor_power(proto.decode_motor_power(payload))
            elif rtype == proto.TELEM:
                if not telem_size_warned:
                    telem_size_warned = True
                    log_event(f"robot telemetry is {len(payload)} B, this script expects {proto.TELEM_FMT.size} B: "
                              "flash robot_slave from this repo (telemetry ignored until then)", rr.TextLogLevel.ERROR)
            elif rtype == proto.LOG:
                print(f"[master] {payload.decode('utf-8', errors='replace')}")
    if frame_reader.bad != bad_before:
        print(f"[master] undecodable bytes: {bytes(frame_reader.junk).decode('ascii', errors='replace')!r}")

while True:
    serial_loop()