import json
import threading
import time

from pathlib import Path

import serial

# ==================== SERIAL ==================== #
# --- Config --- #
SERIAL_PORT = "COM9"
BAUD_RATE = 115200

# ==================== SERVOS ==================== #
# every pos/speed/acc list below follows this order
GRIPPER_ID = 10
SHOULDER_ID = 9
ELBOW_ID = 20
WRIST_ROTATE_ID = 11 #UPPER LIMIT 3858, LOWER LIMIT ... USE SPEED -800 FOR ONE AND 800 FOR THE OTHER
WRIST_DOWN_ID = 6
UNCAPPER_ID = 22
ARM_IDS = [GRIPPER_ID,ELBOW_ID,SHOULDER_ID, WRIST_ROTATE_ID, WRIST_DOWN_ID, UNCAPPER_ID]
#ARM_IDS = [1]
ACC = 200        #  0 to 254, used when a pose gives none
SPEED = 600   # default speed (steps/s, -3400..3400), used when a pose gives none and for x

# Angle limits (registers 9-12), saved at startup into any servo that doesn't have them; applies at once.
# Factory 0..4095 = one turn. -30719..30719 = about 7.5 turns each way. (0, 0) saved = the servo won't move.
ARM_LIMITS = (-30719, 30719)
# Servos that don't take ARM_LIMITS get their own (min, max). Servo 15 (HX-65HM) refuses multi-turn: one turn.
SERVO_LIMITS = {15: (0, 4095), }
# Servos whose stored position offset must stay 0 (raw positions; the horn is mounted so the joint stays clear of
# the 0/4095 wrap). Startup sets their offset to 0 if it isn't, and z / k never touch them.
RAW_SERVOS = {15}

def offset_ids():
    return [sid for sid in ARM_IDS if sid not in RAW_SERVOS]

def limits_for(sid):
    return SERVO_LIMITS.get(sid, ARM_LIMITS)

# a saves each servo's limits here before its first write; b writes them back without a power-cycle.
LIMITS_BACKUP = Path(__file__).with_name("limits_backup.json")

# --- Start-relative servos: they skip, so their absolute reading can't be trusted. Their position at startup counts
# as HOME: start with the wrist_rotate at WRIST_ROTATE_HOME (a target X goes to startup + (X - its value here)). Calibrating (k / z / u) keeps that start where it was. --- #
WRIST_ROTATE_HOME = 0      # wrist_rotate poses are steps from where it is at startup (start it in the
                           # ROTATE_GRIPPER_1 orientation: that is 0). The gripper and wrist_down use their own
                           # (absolute) readings.
START_RELATIVE = {sid: home for sid, home in {WRIST_ROTATE_ID: WRIST_ROTATE_HOME}.items()
                  if home is not None}   # servo id -> what its startup position counts as

# ==================== GRIPPER ==================== #
# --- Gripper: gc closes until |load| >= GRIP_LOAD for GRIP_LOAD_TIME with the jaws stopped (they moved less than
# STALL_PROGRESS steps in that time), then squeezes with that load (capped at GRIP_HOLD_MAX) until the gripper next
# moves. At a high GRIP_SPEED the load is also high while the jaws close on nothing, so it can't tell a grip on its
# own. Each reading is printed: GRIP_LOAD must be below the load once it has stopped on an object. --- #
GRIP_OPEN = 1038        # set these two to the gripper's real ends
GRIP_CLOSED = 2990      # fully closed with nothing in it
GRIP_SPEED = 3400
GRIP_LOAD = 900         # |load| that counts as gripping
GRIP_LOAD_TIME = 0.3   # seconds the load must stay high with the jaws stopped
GRIP_HOLD_MAX = 750     # cap on the hold torque, 0..1000. Keep it under 800: above 80 % for 2 s the servo drops
                        # itself to 20 % (its registers 34-36) and lets go
GRIP_TIMEOUT = 5.0      # seconds before it gives up and holds where it is
SLIM_BLOCK_POS = 2900   # gripper stopped past this (towards GRIP_CLOSED) on its last grip = slim wooden block.
                        # Every grip prints where it stopped: set this between the stop on a normal block and
                        # the stop on a slim one.

UNCAP_DROP_TRAVEL = 0.65   # where it opens to: 0 = GRIP_OPEN, 1 = GRIP_CLOSED. The same spot however hard the
                           # bottle was squeezed
UNCAP_DROP_SPEED = GRIP_SPEED
UNCAP_DROP_WAIT = 0.5       # extra seconds after it has opened, before TO_UNCAPPER_2 / the regrip

# ==================== STALL WATCH ==================== #
# --- Stall watch: while a servo moves to its goal the bridge keeps reading it. If it gets no STALL_PROGRESS steps
# closer for STALL_TIME and its |load| is at or above STALL_LOAD, the bridge CUTS ITS TORQUE (limp until its next
# move). Stuck with low load (eg. clamped by its angle limits) is only reported. gc is not watched (gripping is
# meant to stall). STALL_TIME = 0 turns it off. --- #
STALL_LOAD = 700        # |load| that counts as straining (1..1023, same units as GRIP_LOAD)
STALL_TIME = 0.4        # seconds without progress
STALL_PROGRESS = 30     # steps it must get closer within STALL_TIME

# ==================== UNCAPPER ==================== #
''''
1. let go of bottle
1. put elbow down to reach bottle, hold it there with a regrip
2. uncapper starts
3. attempt to pull using WRIST_DOWN_ID
4. above certain threshold of trying to pull up, when can pull up, push bottle back down (in order to push the lid) before pushing up
5. 

'''
# --- g (or uc) = clockwise, h (or uac) = anticlockwise, until Enter. If uc turns it anticlockwise, make UNCAPPER_SPEED negative. --- #
UNCAPPER_SPEED = 3400       # steps/s, -3400..3400
UNCAPPER_ACC = 0            # while speeding up (units of 100 steps/s^2); stopping uses JOG_STOP_ACC
UNCAPPER_LOAD_PRINT = 0.2    # seconds between load readouts while it spins

# --- UNSCREW_CAP: the uncapper unscrews at UNCAPPER_SPEED. CAP_DETECT = True: every PROBE_EVERY the wrist tries to
# lift (slowly towards PROBE_RANGE higher), once the uncapper has turned MIN_CAP_TURNS. |load| PROBE_LOAD for
# PROBE_LOAD_TIME = cap still on: back down to where it was, try again later. Moved LID_FREE_STEPS with the load
# still under PROBE_LOAD = lid off: the uncapper stops,
# the wrist pushes down PUSH_DOWN (presses the lid back) and lifts LID_OFF_LIFT. Every try is printed: tune from that.
# CAP_DETECT = False (fallback): spin CAP_TURNS turns, then the same: let go (RELEASE_TURNS g's way), push down
# PUSH_DOWN. The sequence then goes on (AWAY_FROM_UNCAPPER). --- #
CAP_DETECT = True
UNSCREW_DIRECTION = -1   
PROBE_EVERY = 0.5        # seconds between tries
PROBE_RANGE = 150        # steps each try aims up (higher number = up)
PROBE_SPEED = 200        # steps/s while trying (slow, so it stops before it pulls hard)
PROBE_LOAD = 300         # |wrist load| that means the cap is still holding (1..1023)
PROBE_LOAD_TIME = 0.05   # seconds the load must stay high (ignores the spike when it starts moving)
LID_FREE_STEPS = 100      # moved this far up with the load still under PROBE_LOAD = lid off
MIN_CAP_TURNS = 2.5      # no tries before the uncapper has turned this much (a held cap flexes like a spring)
LID_OFF_LIFT = 100       # once it has let go: wrist goes up this far first
PUSH_DOWN = 300          # then pushes the bottle down this far from there (forces the lid down the chute)
WRIST_SPEED = 3000       # steps/s for the push down / lift
CAP_TURNS = 3            # fallback: turns before it stops
CAP_TIMEOUT = 4.0       # seconds before it gives up (keeps hold of the cap, the sequence goes on)
RELEASE_TURNS = 2.5      # once it's done: uncapper turns g's way (lets go of the cap)
RELEASE_TIMEOUT = 4.0    # seconds before the let-go spin stops anyway
UNCAPPER_STALL_LOAD = 900   # uncapper |load| that means the cap is jammed (g / h print it): stops like a timeout
UNCAPPER_STALL_TIME = 0.5   # ... for this long. 0 = no jam check

# ==================== WAITS IN SEQUENCES ==================== #
ARRIVE_TIMEOUT = 3.0   # ARRIVED gives up after this many seconds

# ==================== MANUAL MODE ==================== #
# --- m: manual mode, same layout as the controller's. A joint moves while its key is held: MANUAL_SPEED towards that
# end of MANUAL_RANGE. The ranges are what the working poses cover (same in esp32_controller_armSeqTest.py). They are
# per joint: they can't stop the arm hitting something in a bad combination. --- #
MANUAL_RANGE = {SHOULDER_ID: (-1760, 2711), ELBOW_ID: (1680, 3170), WRIST_ROTATE_ID: (0, 2080),
                WRIST_DOWN_ID: (1685, 3733), GRIPPER_ID: (min(GRIP_OPEN, GRIP_CLOSED), max(GRIP_OPEN, GRIP_CLOSED))}
MANUAL_SPEED = {SHOULDER_ID: 1500, ELBOW_ID: 800, WRIST_ROTATE_ID: 1500, WRIST_DOWN_ID: 800, GRIPPER_ID: 1500}   # steps/s
MANUAL_DIRECTION = {SHOULDER_ID: 1, ELBOW_ID: -1, WRIST_ROTATE_ID: 1, WRIST_DOWN_ID: 1,   # 1 = right / up adds steps.
                    GRIPPER_ID: 1 if GRIP_CLOSED > GRIP_OPEN else -1}                     # Backwards? flip it
MANUAL_NAMES = {SHOULDER_ID: "shoulder", ELBOW_ID: "elbow", WRIST_ROTATE_ID: "wrist rotate",
                WRIST_DOWN_ID: "wrist down", GRIPPER_ID: "gripper"}
MANUAL_ACC = 50             # 0..254 (units of 100 steps/s^2)
MANUAL_NUDGE = 40           # steps per , or . tap
MANUAL_HOLD_KEYS = {        # key -> (joint, 1 = right / up / close, -1 = left / down / open)
    "right": (SHOULDER_ID, 1), "left": (SHOULDER_ID, -1),
    "up": (ELBOW_ID, 1), "down": (ELBOW_ID, -1),
    "d": (WRIST_ROTATE_ID, 1), "a": (WRIST_ROTATE_ID, -1),
    "w": (WRIST_DOWN_ID, 1), "s": (WRIST_DOWN_ID, -1),
    "e": (GRIPPER_ID, 1), "q": (GRIPPER_ID, -1),
}
MANUAL_NUDGE_KEYS = {",": -1, ".": 1}
MANUAL_KEY_CODES = {"left": 0x25, "up": 0x26, "right": 0x27, "down": 0x28, ",": 0xBC, ".": 0xBE, "space": 0x20,
                    "esc": 0x1B, **{k: ord(k.upper()) for k in "wasdqefg"}}   # Windows virtual-key codes
MANUAL_POLL = 0.02          # seconds between key checks

# ==================== BENCH TOOLS ==================== #
# Zeroing only happens when you press z. The offset is saved in each servo, so every later run reads the
# same numbers; startup only reads and reports the offsets, it never writes them.
ZERO_TARGET = 0         # what the current pose reads after z: one number, or one per ARM_IDS entry.
                        # 0 puts each servo at the bottom of its 0-4095 limit; 2048 leaves room both ways.
TELEOP_INTERVAL = 0.5  # seconds between position prints in teleop (t)

# --- v: i j k l spin JOG_SERVOS (first, second), space = stop, Enter / Esc = leave (always leave this way:
# the mode is saved in the servo). --- #
JOG_SERVOS = [9,1]
JOG_SPEED = [3400, 3400]     # steps/s for each, 0..3400
JOG_ACC = 50               # while speeding up (units of 100 steps/s^2)
JOG_STOP_ACC = 250         # braking on stop
JOG_KEYS = {
    "i": (+1, +1),   # both positive
    "j": (-1, -1),   # both negative
    "k": (+1, -1),   # first positive, second negative
    "l": (-1, +1),   # first negative, second positive
}

# --- f: same keys as v, but each sends JOG_SERVOS to an end of POS_JOG_ENDS (+1 = max, -1 = min).
# Narrow these to the joint's real travel before using it on the arm. --- #
POS_JOG_ENDS = [(0, 4095), (0, 4095)]   # one turn
POS_JOG_SPEED = [3400, 3400]   # steps/s for each, 0..3400
POS_JOG_ACC = 20

def pose(pos, speed=None, acc=None):
    """One target, lists in arm order (the order of the full arm's ARM_IDS). 4096 steps per turn, 2048 = 180 deg.
    If ARM_IDS has fewer servos than a list, only the first len(ARM_IDS) entries are used (e.g. 2 bench servos
    get the first 2 values). speed / acc: one number for all, or a list in the same order."""
    return {"pos": pos, "speed": SPEED if speed is None else speed, "acc": ACC if acc is None else acc}

class by:
    """In a pose's positions: that servo's current position + amount, read just before the move.
    eg. pose([None, by(200), None, None, by(-150), None]) = elbow 200 further, wrist_down 150 back."""
    def __init__(self, amount):
        self.amount = amount

    def __repr__(self):
        return f"by({self.amount:+d})"

# ==================== POSES ==================== #
#WRIST ROTATE NEED HARDWARE FIX. 
# --- Poses ---  ARM_IDS = [GRIPPER_ID,ELBOW_ID,SHOULDER_ID, WRIST_ROTATE_ID, WRIST_DOWN_ID, UNCAPPER_ID] #
HOME = pose([1250,  3170,   1000,   None, 1625, None],    speed=[400, 1040, 4000, 4000, 2000, 500])

SHOULDER_ZERO = pose([None,  None, 1000,   None, None, None],    speed=[400, 1040, 4000, 4000, 2000, 500])
HOME_HOLDING = pose([None] + HOME["pos"][1:], speed=HOME["speed"])   # HOME, gripper left as it is
LIFT = pose([None, 2158, None, None, None, None], speed=[0,2500,1500,0, 300, 0]) #2.0:1.00 ratioR
LIFT_DEPOSIT = pose([None, 2500, 3711, None, 2286, None], speed=[0,1000,1500,0, 2000, 0]) #2.0:1.00 ratioR (from front)
#2320
TO_UNCAPPER = pose([None, 2200, 3911, None, 2015, None], speed=[1905,500,4000,0, 0, 0]) #127:493:261 rtio #4191 shld be actual
TO_UNCAPPER_2 = pose([None, 2200, None, None, 1865, None], speed=[1905,500,4000,0, 0, 0]) #127:493:261 rtio
AWAY_FROM_UNCAPPER = pose([None, 2200, None, None, 2230, None], speed=[1905,500,4000,0, 0, 0])
TO_BASKET = pose([None, 1680, 1000, None, 3933, None], speed=[1905,6945,4095,0, 0, 0]) #127:493:261 rtio
LIFT_BOX_DEPOSIT = pose([None, 1932, None, None, 2917, None], speed=[1905,6945,4095,0, 0, 0]) #127:493:261 rtio (from back)
REVERSE_SHOULDER = pose([None, None, 1000, None, None, None], speed=[0,1500,8000,0, 1000, 0]) #2.0:1.00 ratio
REVERSE_LIFT = pose([None, 3170, 1000, None, 1748, None], speed=[0,1400,8000,0, 1000, 0]) 

ROTATE_GRIPPER_1 = pose([None, None, None, 0, None, None], speed=[0,0,0,2000, 0, 0])
ROTATE_GRIPPER_2 = pose([None, None, None, 2080, None, None], speed=[0,0,0,2000, 0, 0])
ARMTESTPOSE1 = pose([None, None, None, 725, None, None], speed=1500)
ARMTESTPOSE2 = pose([None, None, None, -1335, None, None], speed=1500)

UNLIDDER_SHOULDER = pose([None, 2170, -1760, None, None, None], speed=[0, 0,2000,0,0,0])
UNLIDDER_PREPARE = pose([None, 2700, -1760, None, 2100, None], speed=[0, 3000,2000,0,3000,0])
UNLIDDER_PREPARE_2 = pose([None, None, -1760, None, 1835, None], speed=[0, 0,1000,0,3000,0])
UNLIDDER_REMOVE = pose([None, 2170, -1760, None, 2070, None], speed=[0, 3000,2000,0,500,0])

PUSHING_FLICK = pose([None, None, None, None, by(-100), None], speed=[GRIP_SPEED, 0, 0, 0, 2000, 0])

# ==================== GRIPPER STEPS ==================== #
# In a sequence: close the gripper until it grips (same as gc), keep squeezing with that force, then go on to
# the next step. If nothing is gripped (reached GRIP_CLOSED, timed out, no reply) the rest of the sequence is
# skipped. Poses after it should leave the gripper None: a pose that moves the gripper ends the squeeze.
GRIP_UNTIL_HELD = {"grip_until_held": True}

# In a sequence, after a grip: the gripper's torque limit goes back to full (1000) and its goal stays where the grip
# left it (fully closed), so it squeezes as hard as the servo can until the gripper next moves. Hot if held long.
SQUEEZE_HARD = {"squeeze_hard": True}

OPEN = pose([GRIP_OPEN, None, None, None, None, None], speed=[GRIP_SPEED, 0, 0, 0, 0, 0])

UNCAP_DROP = pose([round(GRIP_OPEN + UNCAP_DROP_TRAVEL * (GRIP_CLOSED - GRIP_OPEN)), None, None, None, None, None],
                  speed=[UNCAP_DROP_SPEED, 0, 0, 0, 0, 0])

# ==================== UNCAPPER STEPS ==================== #
# In a sequence: unscrew the cap (settings: UNSCREW_CAP block above). If the lid doesn't come off (CAP_TIMEOUT or
# Enter) the rest of the sequence is skipped.
UNSCREW_CAP = {"unscrew_cap": True}

# ==================== WAIT / STOP STEPS ==================== #
# In a sequence: wait until the servos the last pose / OPEN moved have got there (within 20 steps), at most
# ARRIVE_TIMEOUT seconds. Without it the next step starts straight away (eg. a grip while OPEN is still opening).
ARRIVED = {"arrived": True}

# ==================== BRANCHES ==================== #
def if_slim(slim, otherwise):
    """Sequence step that picks a branch when it is reached: `slim` if the gripper's last grip (gc or
    GRIP_UNTIL_HELD) stopped past SLIM_BLOCK_POS (a slim wooden block), else `otherwise`. Either can be a pose,
    a sequence, or [] (nothing). If the gripper has moved since its last grip, it counts as not slim."""
    return {"if_slim": True, "slim": slim, "otherwise": otherwise}

def if_gripping(then, otherwise):
    """Step that picks a branch when it is reached: `then` if the last gripper command was a grip (gc or
    GRIP_UNTIL_HELD), else `otherwise` (it was an open, or nothing yet)."""
    return {"if_gripping": True, "then": then, "otherwise": otherwise}

def alternate(first, second):
    """Step that runs `first` and `second` in turn, one per press. The first press picks whichever is further
    from where the arm is now. Either can be a pose or a sequence."""
    return {"alternate": [first, second], "last": None}

# ==================== SEQUENCES ==================== #
# --- Sequences: lists of poses, waits and GRIP_UNTIL_HELD --- #
PICK_UP = [LIFT, 0.8, if_slim(slim=[], otherwise=[TO_UNCAPPER, TO_UNCAPPER_2])]   # c (UNCAP_BOTTLE) carries on from here
UNCAP_BOTTLE = [UNCAP_DROP, ARRIVED, UNCAP_DROP_WAIT, TO_UNCAPPER_2, ARRIVED, GRIP_UNTIL_HELD, 0.2, PUSHING_FLICK, 0.2, UNSCREW_CAP,
                AWAY_FROM_UNCAPPER]   # run from TO_UNCAPPER (after w)
PUT_DOWN = [REVERSE_SHOULDER, 0.8, REVERSE_LIFT, HOME_HOLDING]   # keeps hold of the bottle: OPEN lets go
PICK_BASKET = [LIFT, TO_BASKET]
GO_DEPOSIT_FROM_UNCAPPER = [AWAY_FROM_UNCAPPER, 0.8, REVERSE_SHOULDER, 0.8, LIFT_DEPOSIT]
UNLID_SEQ = [SQUEEZE_HARD, LIFT, 1.0, UNLIDDER_SHOULDER, 1.0, UNLIDDER_PREPARE, 1.0, UNLIDDER_PREPARE_2, 1.0, UNLIDDER_REMOVE]
GO_HOME_FROM_UNLIDDER = [UNLIDDER_REMOVE, 1.0, REVERSE_SHOULDER, 1.0, REVERSE_LIFT, HOME_HOLDING]   # keeps hold
GO_DEPOSIT_FROM_UNLIDDER = [UNLIDDER_REMOVE, 1.0, REVERSE_SHOULDER, 1.0, LIFT_DEPOSIT]
ARMTEST1 = [ARMTESTPOSE1]
ARMTEST2 = [ARMTESTPOSE2]

UNCAP_OR_OPEN = if_gripping(then=UNCAP_BOTTLE, otherwise=OPEN)   # after a let-go: gc, then c to retry
ROTATE_GRIPPER = alternate(ROTATE_GRIPPER_1, ROTATE_GRIPPER_2)

# ==================== KEYS ==================== #
LET_GO_KEY = "c"   # pressed (no Enter) while any sequence runs: stops it (and the unscrew) and opens the gripper

# --- keybinds (a single pose works too) --- #
KEYS = {
    "w": PICK_UP,
    "SZ": SHOULDER_ZERO,
    "s": PUT_DOWN,
    "p": PICK_BASKET,
    "ar": ARMTEST1,
    "acr": ARMTEST2,
    "H": HOME,
    "c": UNCAP_OR_OPEN,
    "rg": ROTATE_GRIPPER,   # ROTATE_GRIPPER_1 / ROTATE_GRIPPER_2, in turn
    "o": GO_DEPOSIT_FROM_UNCAPPER,
    "j": LIFT_BOX_DEPOSIT,
    "J": UNLID_SEQ,
    "Jh": GO_HOME_FROM_UNLIDDER,      # back from the unlidder to HOME (still holding)
    "Jo": GO_DEPOSIT_FROM_UNLIDDER,   # back from the unlidder to LIFT_DEPOSIT
    "L": LIFT_DEPOSIT
    # "v": ARMTEST2,
}

start_pos = {}
start_ref = {}   # START_RELATIVE servo id -> its reading at startup (what START_RELATIVE[id] maps to)
latest_pos = None
latest_offsets = None
latest_regs = None
latest_zero = None
pos_event = threading.Event()
offsets_event = threading.Event()
regs_event = threading.Event()
zero_event = threading.Event()
teleop_active = threading.Event()
ready_event = threading.Event()
stop_event = threading.Event()
grip_torque_low = False
grip_stop_pos = None      # None = the gripper moved since its last grip
gripper_gripping = False  # last gripper command was a grip (if_gripping reads this)
sequence_running = False  # LET_GO_KEY only counts while this is set
let_go_pressed = False


send_lock = threading.Lock()   # manual mode grips in a thread while the main one moves the joints


def send(ser, msg):
    with send_lock:
        ser.write((json.dumps(msg, separators=(",", ":")) + "\n").encode("utf-8"))


def reader(ser):
    global latest_pos, latest_offsets, latest_regs, latest_zero
    while not stop_event.is_set():
        try:
            raw = ser.readline()
        except serial.SerialException as e:
            print(f"serial error: {e}")
            stop_event.set()
            return
        text = raw.decode("utf-8", errors="ignore").strip()
        if not text.startswith("{"):
            continue
        try:
            msg = json.loads(text)
        except json.JSONDecodeError:
            continue
        kind = msg.get("type")
        if kind == "ready":
            ready_event.set()
        elif kind == "pos":
            latest_pos = msg
            pos_event.set()
        elif kind == "zero":
            latest_zero = msg
            zero_event.set()
        elif kind == "offsets":
            latest_offsets = msg
            offsets_event.set()
        elif kind == "stall":
            if msg["cut"]:
                print("\nSTALL servo {}: stuck at {} (goal {}) with load {}: TORQUE CUT, limp until its next move\n> "
                      .format(msg["id"], msg["pos"], msg["goal"], msg["load"]), end="", flush=True)
            else:
                print("\nservo {} stopped at {}, short of goal {} (load {}, low): angle limit / blocked?\n> "
                      .format(msg["id"], msg["pos"], msg["goal"], msg["load"]), end="", flush=True)
            continue
        elif kind == "regs":
            latest_regs = msg
            regs_event.set()
            continue
        if teleop_active.is_set() and kind in ("pos", "ack"):
            continue
        print(f"\n[esp32] {text}\n> ", end="", flush=True)


def read_positions(ser, timeout=2.0, ids=None):
    pos_event.clear()
    send(ser, {"cmd": "read", "ids": ARM_IDS if ids is None else ids})
    if not pos_event.wait(timeout):
        print("no position reply from the ESP32")
        return None
    return latest_pos


def read_regs(ser, addr, length, timeout=2.0, ids=None):
    regs_event.clear()
    send(ser, {"cmd": "regs", "ids": ARM_IDS if ids is None else ids, "addr": addr, "len": length})
    if not regs_event.wait(timeout):
        print("no regs reply from the ESP32")
        return None
    return latest_regs


def word(b, i):
    return b[i] | (b[i + 1] << 8)


def offset_value(raw):
    # sign in bit 11
    mag = raw & 0x7FF
    return -mag if raw & 0x800 else mag


def show_offsets(ser):
    m = read_regs(ser, 31, 2)
    if not m:
        return
    for sid, b, ok in zip(m["ids"], m["data"], m["ok"]):
        if not ok:
            print(f"  servo {sid}: no reply")
            continue
        off = offset_value(word(b, 0))
        note = "raw positions" if off == 0 else "NOT ZERO: positions are shifted by this offset"
        print(f"  servo {sid}: offset {off} ({note})")


def show_limits(ser):
    m = read_regs(ser, 9, 4)
    if not m:
        return
    print_limits(m)
    print("position offsets (registers 31-32):")
    show_offsets(ser)


def print_limits(m):
    print("angle limits (registers 9-10 = min, 11-12 = max):")
    for sid, b, ok in zip(m["ids"], m["data"], m["ok"]):
        if not ok:
            print(f"  servo {sid}: no reply")
            continue
        print(f"  servo {sid}: min {signed_word(word(b, 0))}, max {signed_word(word(b, 2))}"
              f"   (bytes {' '.join(f'{x:02X}' for x in b)})")


def limit_bytes(value):
    # sign in bit 15, like goal positions (-30719 -> FF F7)
    if not -30719 <= value <= 30719:
        raise SystemExit(f"limit {value} must be -30719..30719")
    raw = (-value) | 0x8000 if value < 0 else value
    return [raw & 0xFF, raw >> 8]


def signed_word(raw):
    return -(raw & 0x7FFF) if raw & 0x8000 else raw


def write_limits(ser, ids, rows, persist=False, timeout=10.0):
    regs_event.clear()
    send(ser, {"cmd": "set_limits", "ids": ids, "data": rows, "persist": 1 if persist else 0})
    if not regs_event.wait(timeout):
        print("no reply from the ESP32 after writing the limits")
        return None
    return latest_regs


def load_limits_backup():
    if not LIMITS_BACKUP.exists():
        return {}
    return json.loads(LIMITS_BACKUP.read_text())


def widen_limits(ser, persist=False):
    m = read_regs(ser, 9, 4)
    if not m or not all(m["ok"]):
        print("could not read the current limits from every servo: nothing written")
        return
    saved = load_limits_backup()
    new = {str(sid): b for sid, b in zip(m["ids"], m["data"]) if str(sid) not in saved}
    if new:
        saved.update(new)
        LIMITS_BACKUP.write_text(json.dumps(saved))
        print(f"saved the current limits of servo(s) {list(new)} to {LIMITS_BACKUP}")
    else:
        print(f"every servo already has a backup in {LIMITS_BACKUP}, kept (from before its first a)")
    rows = [limit_bytes(limits_for(sid)[0]) + limit_bytes(limits_for(sid)[1]) for sid in ARM_IDS]
    m = write_limits(ser, ARM_IDS, rows, persist)
    if m:
        print_limits(m)
        refused = [sid for sid, b, ok, want in zip(m["ids"], m["data"], m["ok"], rows) if not ok or list(b) != want]
        if refused:
            print(f"  WARNING: servo(s) {refused} did not take their limits (see above); add them to SERVO_LIMITS "
                  "with the range they accept")
        if persist:
            print("  SAVED in the servos (applies now). Undo: b writes the saved originals back.")
        else:
            print("  temporary: lasts until the servos lose power (or b). Power-cycle + l should show the old limits.")


def restore_limits(ser):
    saved = load_limits_backup()
    ids = [sid for sid in ARM_IDS if str(sid) in saved]
    missing = [sid for sid in ARM_IDS if str(sid) not in saved]
    if missing:
        print(f"no saved limits for servo(s) {missing}: left alone")
    if not ids:
        return
    data = [saved[str(sid)] for sid in ids]
    m = write_limits(ser, ids, data, persist=True)
    if m:
        print_limits(m)
        if all(m["ok"]) and m["data"] == data:
            print(f"restored. {LIMITS_BACKUP} can be deleted now (or kept; a will reuse it)")
        else:
            print("WARNING: the read-back doesn't match the backup, keep the file and try b again")


def zero_offsets(ser, target=None, timeout=10.0, ids=None):
    target = ZERO_TARGET if target is None else target
    ids = offset_ids() if ids is None else ids
    if not ids:
        print(f"no servos to zero: {sorted(RAW_SERVOS)} keep offset 0 (RAW_SERVOS)")
        return None
    zero_event.clear()
    send(ser, {"cmd": "zero", "ids": ids, "target": target})
    if not zero_event.wait(timeout):
        print("no zero reply from the ESP32")
        return None
    m = latest_zero
    turned = []
    for sid, p, off, res in zip(m["ids"], m["pos"], m["offset"], m["result"]):
        print(f"  servo {sid}: {res} (position {p}, offset {off})")
        if res == "full turn off":
            turned.append(sid)
    if turned:
        print(f"WARNING: servo(s) {turned} read a whole turn (about 4096) away from the target.")
        print("  The offset is set, but the offset register can't remove a full turn (it only holds -2047..2047).")
        print("  Power-cycle those servos, restart this script, then press r: they should read the target.")
        print("  If they still read ~4096, the turn counter survives power-up: press k (built-in calibration) instead.")
    return m


def calibrate(ser, timeout=10.0):
    ids = offset_ids()
    if not ids:
        print(f"no servos to calibrate: {sorted(RAW_SERVOS)} keep offset 0 (RAW_SERVOS)")
        return None
    zero_event.clear()
    send(ser, {"cmd": "cali", "ids": ids})
    if not zero_event.wait(timeout):
        print("no calibration reply from the ESP32")
        return None
    m = latest_zero
    for sid, p, off, res in zip(m["ids"], m["pos"], m["offset"], m["result"]):
        print(f"  servo {sid}: {res} (position {p}, offset {off})")
    print("  expected: every position about 2048. If not, power-cycle the servos and press r before trusting it.")
    return m


def clear_offsets(ser, timeout=10.0, ids=None):
    offsets_event.clear()
    send(ser, {"cmd": "clear_offsets", "ids": ARM_IDS if ids is None else ids})
    if not offsets_event.wait(timeout):
        print("no offsets reply from the ESP32")
        return None
    m = latest_offsets
    for sid, was, now, ok in zip(m["ids"], m["was"], m["now"], m["ok"]):
        if not ok:
            print(f"  servo {sid}: could not clear the offset (read {now}, was {was})")
        elif was != 0:
            print(f"  servo {sid}: offset {was} -> 0")
        else:
            print(f"  servo {sid}: offset already 0")
    return m


def teleop(ser, interval=TELEOP_INTERVAL):
    stop_teleop = threading.Event()
    cali_request = threading.Event()
    paused = threading.Event()

    def read_keys():
        try:
            while True:
                line = input().strip().lower()
                if line == "k":
                    paused.set()
                    answer = input("calibrate: current pose becomes ~2048, saved in the servos. type y to confirm: ")
                    if answer.strip().lower() == "y":
                        cali_request.set()
                    else:
                        print("cancelled")
                    paused.clear()
                elif line == "":
                    break
        except EOFError:
            pass
        stop_teleop.set()

    send(ser, {"cmd": "torque", "ids": ARM_IDS, "on": 0})
    teleop_active.set()
    print("teleop: torque off, move the arm by hand. Enter = stop and hold, k + Enter = calibrate this pose.")
    print(f"  ids: {ARM_IDS}")
    threading.Thread(target=read_keys, daemon=True).start()
    try:
        while not stop_teleop.is_set() and not stop_event.is_set():
            if cali_request.is_set():
                cali_request.clear()
                before = read_start_relative(ser)
                calibrate(ser)
                keep_start_through(ser, before)
                send(ser, {"cmd": "torque", "ids": ARM_IDS, "on": 0})
                reply = read_positions(ser)
                if reply:
                    start_pos.clear()
                    start_pos.update({sid: p for sid, p, ok in zip(reply["ids"], reply["pos"], reply["ok"]) if ok})
                    print(f"  startup position (used by x) is now {start_pos}")
            elif not paused.is_set():
                reply = read_positions(ser)
                if reply:
                    shown = [p if ok else None for p, ok in zip(reply["pos"], reply["ok"])]
                    print(f"  pos: {shown}")
            stop_teleop.wait(interval)
    finally:
        send(ser, {"cmd": "torque", "ids": ARM_IDS, "on": 1})
        teleop_active.clear()
        print("teleop off: holding the current position")


def move(ser, ids, positions, speed=SPEED, acc=ACC, watch=True):
    def per_servo(v):
        return v if isinstance(v, list) else [v] * len(ids)

    speeds, accs = per_servo(speed), per_servo(acc)
    keep = [i for i, p in enumerate(positions) if p is not None]
    if not keep:
        return
    ids = [ids[i] for i in keep]
    positions = [positions[i] for i in keep]
    speeds = [speeds[i] for i in keep]
    accs = [accs[i] for i in keep]
    global grip_torque_low, grip_stop_pos, gripper_gripping
    if grip_torque_low and GRIPPER_ID in ids:
        send(ser, {"cmd": "torque_limit", "ids": [GRIPPER_ID], "limit": 1000})
        grip_torque_low = False
    if GRIPPER_ID in ids:
        grip_stop_pos = None
        gripper_gripping = False
    print(f"moving {ids} -> {positions} (speed {speeds}, acc {accs})")
    msg = {"cmd": "move", "ids": ids, "pos": positions, "acc": accs, "speed": speeds}
    if watch and STALL_TIME > 0:
        msg["stall"] = [STALL_LOAD, round(STALL_TIME * 1000), STALL_PROGRESS]
    send(ser, msg)
    last_goals.clear()
    last_goals.update(zip(ids, positions))


last_goals = {}   # servo id -> goal of the last move() (ARRIVED waits for these)


def wait_arrived(ser):
    if not last_goals:
        return
    end = time.monotonic() + ARRIVE_TIMEOUT
    gripper_seen = None   # (position, time it got there): the gripper stopped short (eg. opening a bit) counts as there
    while time.monotonic() < end and not sequence_stopped():
        reply = read_positions(ser, timeout=0.5, ids=list(last_goals))
        if reply:
            off = {sid: p - last_goals[sid] for sid, p, ok in zip(reply["ids"], reply["pos"], reply["ok"])
                   if ok and abs(p - last_goals[sid]) > 20}
            if GRIPPER_ID in off:
                now_pos = last_goals[GRIPPER_ID] + off[GRIPPER_ID]
                if gripper_seen is None or abs(now_pos - gripper_seen[0]) > 3:
                    gripper_seen = (now_pos, time.monotonic())
                elif time.monotonic() - gripper_seen[1] >= 0.3:
                    del off[GRIPPER_ID]
            if not off:
                return
        time.sleep(0.02)
    if sequence_stopped():
        return
    print(f"ARRIVED: still not there after {ARRIVE_TIMEOUT:.0f} s ({off if reply else 'no reply'}), going on")


def load_value(raw):
    # sign in bit 10
    mag = raw & 0x3FF
    return -mag if raw & 0x400 else mag


def grip_close(ser):
    global grip_torque_low, grip_stop_pos, gripper_gripping
    m = read_regs(ser, 56, 2, ids=[GRIPPER_ID])
    if not m or not m["ok"][0]:
        print(f"servo {GRIPPER_ID} did not reply: not moving")
        return False
    if to_servo(GRIPPER_ID, GRIP_CLOSED) is None:
        print(f"servo {GRIPPER_ID}: startup position never read: not moving")
        return False
    now_pos = from_servo(GRIPPER_ID, signed_word(word(m["data"][0], 0)))
    lo, hi = min(GRIP_OPEN, GRIP_CLOSED) - 200, max(GRIP_OPEN, GRIP_CLOSED) + 200
    if not lo <= now_pos <= hi:
        print(f"servo {GRIPPER_ID} reads {now_pos}, outside GRIP_OPEN..GRIP_CLOSED ({GRIP_OPEN}..{GRIP_CLOSED}): not moving.")
        print(f"  {now_pos} - 4096 = {now_pos - 4096}, {now_pos} + 4096 = {now_pos + 4096}: if one of those is where the "
              "gripper really is, the reading is a whole turn off (its range crosses the 0/4095 wrap).")
        return False
    move(ser, [GRIPPER_ID], [to_servo(GRIPPER_ID, GRIP_CLOSED)], speed=GRIP_SPEED, acc=ACC, watch=False)
    gripper_gripping = True
    start = time.monotonic()
    high_since = high_pos = None
    high_loads = []
    pos = None

    def gripped():
        global grip_torque_low, grip_stop_pos
        hold = min(round(sum(high_loads) / len(high_loads)), GRIP_HOLD_MAX)
        print(f"gripped at {pos} (load {load}): squeezing with torque {hold}")
        send(ser, {"cmd": "torque_limit", "ids": [GRIPPER_ID], "limit": hold})
        grip_torque_low = True
        grip_stop_pos = pos
        return True

    while time.monotonic() - start < GRIP_TIMEOUT and not sequence_stopped():
        m = read_regs(ser, 56, 6, timeout=0.5, ids=[GRIPPER_ID])   # 56-57 position, 58-59 speed, 60-61 load
        if not m or not m["ok"][0]:
            continue
        b = m["data"][0]
        pos, load = from_servo(GRIPPER_ID, signed_word(word(b, 0))), load_value(word(b, 4))   # pose numbers
        print(f"  pos {pos:5d}  load {load:5d}")
        now = time.monotonic()
        if abs(load) >= GRIP_LOAD:
            if high_since is None or abs(pos - high_pos) >= STALL_PROGRESS:
                high_since, high_pos, high_loads = now, pos, []
            high_loads.append(abs(load))
            if now - high_since >= GRIP_LOAD_TIME:
                return gripped()
        else:
            high_since = None
            high_loads = []
        if abs(pos - GRIP_CLOSED) <= 15:
            print(f"reached GRIP_CLOSED: nothing gripped (stopped at {pos})")
            grip_stop_pos = pos
            return False
    if sequence_stopped():
        return False
    if high_since is not None:   # still pushing on something that gives slowly (a squashing bottle)
        return gripped()
    print(f"no grip after {GRIP_TIMEOUT} s: holding where it is")
    if pos is not None:
        move(ser, [GRIPPER_ID], [to_servo(GRIPPER_ID, pos)], speed=GRIP_SPEED, acc=ACC, watch=False)
        grip_stop_pos = pos   # after the move, which clears it
        gripper_gripping = True
    return False


def to_servo(sid, p):
    """Pose number -> the servo's own position (start-relative servos: from their startup reading). None if that
    servo's startup position was never read."""
    if sid not in START_RELATIVE:
        return p
    return None if sid not in start_ref else start_ref[sid] + p - START_RELATIVE[sid]


def from_servo(sid, raw):
    """The servo's own position -> pose number."""
    return raw - start_ref[sid] + START_RELATIVE[sid] if sid in START_RELATIVE and sid in start_ref else raw


def read_start_relative(ser):
    reply = read_positions(ser, ids=list(START_RELATIVE)) if START_RELATIVE else None
    return {sid: p for sid, p, ok in zip(reply["ids"], reply["pos"], reply["ok"]) if ok} if reply else {}


def keep_start_through(ser, before):
    """After a calibration changed the servos' offsets: move start_ref by the same amount, so HOME stays put."""
    after = read_start_relative(ser)
    for sid in list(start_ref):
        if sid in before and sid in after and after[sid] != before[sid]:
            start_ref[sid] += after[sid] - before[sid]
            print(f"  servo {sid}: reading moved {after[sid] - before[sid]:+d}, its startup position follows")


def first_n(value):
    return value[:len(ARM_IDS)] if isinstance(value, list) else [value] * len(ARM_IDS)


def is_branch(step):
    return isinstance(step, dict) and "if_slim" in step


def is_gripping_branch(step):
    return isinstance(step, dict) and "if_gripping" in step


def is_alternate(step):
    return isinstance(step, dict) and "alternate" in step


def pose_targets(step):
    """{servo id: position} for the fixed positions a pose / sequence ends up at (by() and waits ignored)."""
    out = {}
    for s in step if isinstance(step, list) else [step]:
        if isinstance(s, dict) and "pos" in s:
            out.update({sid: p for sid, p in zip(ARM_IDS, first_n(s["pos"])) if isinstance(p, int)})
    return out


def pick_alternate(ser, step):
    first, second = step["alternate"]
    if step["last"] is not None:
        choice = 1 - step["last"]
    else:
        targets = [pose_targets(first), pose_targets(second)]
        ids = sorted(set(targets[0]) | set(targets[1]))
        reply = read_positions(ser, ids=ids) if ids else None
        now = {sid: from_servo(sid, p) for sid, p, ok in zip(reply["ids"], reply["pos"], reply["ok"]) if ok} \
            if reply else {}
        far = [sum(abs(t[sid] - now[sid]) for sid in t if sid in now) for t in targets]
        choice = 1 if far[1] > far[0] else 0
    step["last"] = choice
    print(f"alternate: {global_name(step['alternate'][choice])}")
    return step["alternate"][choice]


def global_name(value):
    return next((k for k, v in globals().items() if v is value and k.isupper()), "?")


def holds_slim_block():
    pos = grip_stop_pos
    slim = pos is not None and (pos >= SLIM_BLOCK_POS if GRIP_CLOSED > GRIP_OPEN else pos <= SLIM_BLOCK_POS)
    where = "gripper moved since its last grip" if pos is None else f"last grip stopped at {pos}"
    print(f"{'slim block' if slim else 'not a slim block'} ({where}, SLIM_BLOCK_POS {SLIM_BLOCK_POS})")
    return slim


def resolve_by(ser, pos):
    """by(amount) entries -> current position + amount. A servo that doesn't reply, or would end up outside its
    limits, is left alone (None) for this move."""
    rel = [sid for sid, p in zip(ARM_IDS, pos) if isinstance(p, by)]
    if not rel:
        return pos
    reply = read_positions(ser, ids=rel)
    now = {sid: p for sid, p, ok in zip(reply["ids"], reply["pos"], reply["ok"]) if ok} if reply else {}
    out = []
    for sid, p in zip(ARM_IDS, pos):
        if isinstance(p, by):
            lo, hi = limits_for(sid)
            if sid not in now:
                print(f"  servo {sid}: no position reply, {p} skipped")
                p = None
            elif not lo <= now[sid] + p.amount <= hi:
                print(f"  servo {sid}: {now[sid]} {p} = {now[sid] + p.amount} is outside its limits {(lo, hi)}, skipped")
                p = None
            else:
                p = now[sid] + p.amount
        out.append(p)
    return out


def run(ser, step):
    global grip_torque_low
    if sequence_stopped():
        return False
    if step is ARRIVED:
        wait_arrived(ser)
    elif step is GRIP_UNTIL_HELD:
        if not grip_close(ser):
            print("nothing gripped: rest of the sequence skipped")
            return False
    elif step is UNSCREW_CAP:
        return unscrew_cap(ser)
    elif step is SQUEEZE_HARD:
        send(ser, {"cmd": "torque_limit", "ids": [GRIPPER_ID], "limit": 1000})
        grip_torque_low = False
        print(f"servo {GRIPPER_ID}: squeezing at full torque")
    elif is_alternate(step):
        return run(ser, pick_alternate(ser, step))
    elif is_branch(step):
        return run(ser, step["slim"] if holds_slim_block() else step["otherwise"])
    elif is_gripping_branch(step):
        print(f"last gripper command was {'a grip' if gripper_gripping else 'an open (gc to grip first)'}")
        return run(ser, step["then"] if gripper_gripping else step["otherwise"])
    elif isinstance(step, dict):
        pos = first_n(step["pos"])
        if all(p is None for p in pos):
            print(f"this pose has no positions for the first {len(ARM_IDS)} servo(s): nothing moved")
            return
        for sid, p in zip(ARM_IDS, pos):
            if isinstance(p, int) and to_servo(sid, p) is None:
                print(f"  servo {sid}: startup position never read, its goal {p} skipped")
        pos = [to_servo(sid, p) if isinstance(p, int) else p for sid, p in zip(ARM_IDS, pos)]
        pos = resolve_by(ser, pos)
        move(ser, ARM_IDS, pos, first_n(step["speed"]), first_n(step["acc"]))
    elif isinstance(step, (int, float)):
        end = time.monotonic() + step
        while time.monotonic() < end and not sequence_stopped():
            time.sleep(0.02)
    elif isinstance(step, list):
        for s in step:
            if run(ser, s) is False:
                return False
    else:
        raise TypeError(f"unknown step: {step!r}")
    return True


def run_sequence(ser, step):
    """A key's sequence. LET_GO_KEY pressed while it runs: the rest is skipped (the unscrew stops, servos already
    moving finish their move) and the gripper opens, so a bottle drops back into the holder."""
    global sequence_running, let_go_pressed
    let_go_pressed = False
    sequence_running = True
    print(f"({LET_GO_KEY} = stop and let go)")
    try:
        run(ser, step)
    finally:
        sequence_running = False
    if let_go_pressed:
        let_go_pressed = False
        print(f"{LET_GO_KEY}: stopped, letting go")
        run(ser, OPEN)


def set_mode(ser, ids, mode, timeout=5.0):
    regs_event.clear()
    send(ser, {"cmd": "set_mode", "ids": ids, "mode": mode})
    if not regs_event.wait(timeout):
        print("no reply from the ESP32 after setting the mode")
        return None
    m = latest_regs
    for sid, b, ok in zip(m["ids"], m["data"], m["ok"]):
        print(f"  servo {sid}: " + ("no reply" if not ok else MODE_NAMES.get(b[0], f"mode {b[0]}")))
    return m


MODE_NAMES = {0: "position mode", 1: "VELOCITY mode"}


def spin(ser, signs, acc):
    speeds = [sign * speed for sign, speed in zip(signs, JOG_SPEED)]
    print(f"  spin {JOG_SERVOS} at {speeds} steps/s (acc {acc})")
    send(ser, {"cmd": "spin", "ids": JOG_SERVOS, "speed": speeds, "acc": [acc] * len(JOG_SERVOS)})


def spin_status(ser):
    modes = read_regs(ser, 33, 1, ids=JOG_SERVOS)
    m = read_regs(ser, 46, 14, ids=JOG_SERVOS)
    if not modes or not m:
        return
    for sid, mb, mok, b, ok in zip(m["ids"], modes["data"], modes["ok"], m["data"], m["ok"]):
        if not (ok and mok):
            print(f"    servo {sid}: no reply")
            continue
        print(f"    servo {sid}: {MODE_NAMES.get(mb[0], f'mode {mb[0]}')}, speed set {signed_word(word(b, 0))}, "
              f"measured {signed_word(word(b, 12))}, position {signed_word(word(b, 10))}")


def leave_velocity_mode(ser, ids):
    # without the goal write, the servo drives back to its old goal after the switch
    send(ser, {"cmd": "spin", "ids": ids, "speed": [0] * len(ids), "acc": [JOG_STOP_ACC] * len(ids)})
    time.sleep(0.3)
    reply = read_positions(ser, ids=ids) or read_positions(ser, ids=ids)
    if reply:
        hold = [(sid, p) for sid, p, ok in zip(reply["ids"], reply["pos"], reply["ok"]) if ok]
        if hold:
            send(ser, {"cmd": "move_simple", "ids": [sid for sid, _ in hold], "pos": [p for _, p in hold]})
            print(f"  holding at {dict(hold)}")
            time.sleep(0.2)
        missing = [sid for sid in ids if sid not in dict(hold)]
    else:
        missing = list(ids)
    if missing:
        print(f"  WARNING: no position from {missing}; after the switch they go to their last goal")
    set_mode(ser, ids, 0)


def check_modes(ser):
    m = read_regs(ser, 33, 1)
    if not m:
        return
    stuck = [sid for sid, b, ok in zip(m["ids"], m["data"], m["ok"]) if ok and b[0] != 0]
    if not stuck:
        return
    print(f"WARNING: servo(s) {stuck} are not in position mode (left over from velocity mode?)")
    if input("stop them and switch back to position mode? type y to confirm: ").strip().lower() == "y":
        leave_velocity_mode(ser, stuck)


def velocity_mode(ser):
    try:
        import msvcrt
    except ImportError:
        print("velocity mode reads single keypresses with msvcrt, which is Windows only")
        return
    if input(f"this will switch servos {JOG_SERVOS} to velocity mode (saved in the servos until you leave with "
             "Enter / Esc). type y to confirm: ").strip().lower() != "y":
        print("cancelled")
        return
    names = {k: " / ".join("+" if sign > 0 else "-" for sign in signs) for k, signs in JOG_KEYS.items()}
    spin(ser, [0] * len(JOG_SERVOS), JOG_STOP_ACC)   # speed 0 before the switch
    for attempt in range(3):
        m = set_mode(ser, JOG_SERVOS, 1)
        not_switched = list(JOG_SERVOS) if not m else \
            [sid for sid, b, ok in zip(m["ids"], m["data"], m["ok"]) if not ok or b[0] != 1]
        if not not_switched:
            break
        print(f"  servo(s) {not_switched} not in velocity mode yet, writing it again")
    else:
        print(f"WARNING: servo(s) {not_switched} still don't read back velocity mode, driving anyway")
    spin_status(ser)
    print(f"velocity mode, servos {JOG_SERVOS}: " + ", ".join(f"{k} = {v}" for k, v in names.items())
          + ", space = stop, Enter / Esc = stop and back to position mode")
    try:
        while not stop_event.is_set():
            ch = msvcrt.getwch()
            if ch in ("\x00", "\xe0"):   # arrow / function keys send two characters
                msvcrt.getwch()
                continue
            if ch in ("\r", "\x1b"):
                break
            if ch == " ":
                print("stop")
                spin(ser, [0] * len(JOG_SERVOS), JOG_STOP_ACC)
            elif ch.lower() in JOG_KEYS:
                print(f"{ch.lower()}: {names[ch.lower()]}")
                spin(ser, JOG_KEYS[ch.lower()], JOG_ACC)
            else:
                continue
            time.sleep(0.5)
            spin_status(ser)
    finally:
        print("leaving velocity mode")
        leave_velocity_mode(ser, JOG_SERVOS)


def start_uncapper(ser, speed):
    ids = [UNCAPPER_ID]
    send(ser, {"cmd": "spin", "ids": ids, "speed": [0], "acc": [JOG_STOP_ACC]})   # speed 0 before the switch
    m = set_mode(ser, ids, 1)
    if not m or not m["ok"][0] or m["data"][0][0] != 1:
        print(f"servo {UNCAPPER_ID} did not switch to velocity mode: not spinning")
        leave_velocity_mode(ser, ids)
        return False
    send(ser, {"cmd": "spin", "ids": ids, "speed": [speed], "acc": [UNCAPPER_ACC]})
    return True


def uncapper_spin(ser, direction):
    ids = [UNCAPPER_ID]
    speed = direction * UNCAPPER_SPEED
    if not start_uncapper(ser, speed):
        return
    try:
        print(f"uncapper {UNCAPPER_ID} spinning {'clockwise' if direction > 0 else 'anticlockwise'} "
              f"(speed {speed}). Enter = stop")
        enter = threading.Event()
        threading.Thread(target=lambda: (input(), enter.set()), daemon=True).start()
        peak = 0
        while not enter.is_set() and not stop_event.is_set():
            m = read_regs(ser, 56, 6, timeout=0.5, ids=ids)   # 56-57 position, 58-59 speed, 60-61 load
            if m and m["ok"][0]:
                b = m["data"][0]
                load = load_value(word(b, 4))
                peak = max(peak, abs(load))
                print(f"  load {load:+5d} ({abs(load) / 10:5.1f} % of max torque, peak {peak / 10:.1f} %)   "
                      f"speed {signed_word(word(b, 2)):+5d}   pos {signed_word(word(b, 0)):+6d}")
            enter.wait(UNCAPPER_LOAD_PRINT)
    finally:
        print("uncapper: stopping")
        leave_velocity_mode(ser, ids)


def enter_pressed():
    """Non-blocking: True if Enter was pressed (other keys are thrown away). Unlike input() in a thread, nothing is
    left waiting to swallow the next command. While a sequence runs, LET_GO_KEY counts too (and is remembered)."""
    global let_go_pressed
    import msvcrt
    hit = False
    while msvcrt.kbhit():
        ch = msvcrt.getwch()
        hit = ch in ("\r", "\n") or hit
        if sequence_running and ch == LET_GO_KEY:
            let_go_pressed = True
    return hit or let_go_pressed


def sequence_stopped():
    """Non-blocking: True once the script is closing or LET_GO_KEY was pressed during the sequence."""
    if sequence_running:
        try:
            enter_pressed()
        except ImportError:
            pass
    return stop_event.is_set() or let_go_pressed


def read_wrist_and_uncapper(ser):
    m = read_regs(ser, 56, 6, timeout=0.5, ids=[WRIST_DOWN_ID, UNCAPPER_ID])   # position, speed, load
    if not m or not all(m["ok"]):
        return None
    rows = dict(zip(m["ids"], m["data"]))
    w, u = rows[WRIST_DOWN_ID], rows[UNCAPPER_ID]
    return signed_word(word(w, 0)), load_value(word(w, 4)), signed_word(word(u, 0)), load_value(word(u, 4))


def wrist_to(ser, goal, speed, timeout=3.0):
    move(ser, [WRIST_DOWN_ID], [goal], speed=speed, acc=ACC, watch=False)
    end = time.monotonic() + timeout
    while time.monotonic() < end and not sequence_stopped():
        m = read_regs(ser, 56, 2, timeout=0.5, ids=[WRIST_DOWN_ID])
        if m and m["ok"][0] and abs(signed_word(word(m["data"][0], 0)) - goal) <= 20:
            return True
    print(f"  wrist didn't reach {goal} within {timeout:.0f} s")
    return False


def unwrap(d):
    """Position change across the 0/4095 wrap (readings close enough together to move under half a turn)."""
    return d - 4096 if d > 2048 else d + 4096 if d < -2048 else d


def release_cap(ser):
    """Uncapper turns g's way (opposite to unscrewing) RELEASE_TURNS, so it lets go of the cap."""
    if RELEASE_TURNS <= 0 or not start_uncapper(ser, -UNSCREW_DIRECTION * UNCAPPER_SPEED):
        return
    print(f"uncapper: letting go ({RELEASE_TURNS} turn{'s' if RELEASE_TURNS != 1 else ''} the other way)")
    start = time.monotonic()
    last, turned = None, 0
    try:
        while abs(turned) < RELEASE_TURNS * 4096 and time.monotonic() - start < RELEASE_TIMEOUT:
            if stop_event.is_set() or enter_pressed():
                break
            m = read_regs(ser, 56, 2, timeout=0.5, ids=[UNCAPPER_ID])
            if not m or not m["ok"][0]:
                continue
            pos = signed_word(word(m["data"][0], 0))
            turned += 0 if last is None else unwrap(pos - last)
            last = pos
    finally:
        leave_velocity_mode(ser, [UNCAPPER_ID])
    print(f"uncapper: let go ({abs(turned) / 4096:.2f} turns)")


def up_then_push_down(ser, wpos):
    if LID_OFF_LIFT:
        wrist_to(ser, wpos + LID_OFF_LIFT, WRIST_SPEED)
    wrist_to(ser, wpos + LID_OFF_LIFT - PUSH_DOWN, WRIST_SPEED)


def unscrew_cap(ser):
    speed = UNSCREW_DIRECTION * UNCAPPER_SPEED
    if not start_uncapper(ser, speed):
        return False
    print(f"UNSCREW_CAP: uncapper unscrewing at {speed}, " +
          ("trying to lift the wrist every {:.1f} s".format(PROBE_EVERY) if CAP_DETECT
           else f"spinning {CAP_TURNS} turns (CAP_DETECT off)") + f". Enter = stop, gives up after {CAP_TIMEOUT:.0f} s")
    start = time.monotonic()
    next_probe = start + PROBE_EVERY
    probe = None        # try in progress: {"from", "began", "high_since"}
    last_u = None
    turned = 0          # uncapper steps, unwrapped across the 0/4095 wrap
    tries = 0
    wpos = None
    outcome = None
    stall_since = None
    try:
        while outcome is None:
            now = time.monotonic()
            if stop_event.is_set() or enter_pressed():
                outcome = "stopped"
                break
            if now - start >= CAP_TIMEOUT:
                outcome = "timeout"
                break
            r = read_wrist_and_uncapper(ser)
            if r is None:
                continue
            wpos, wload, upos, uload = r
            if UNCAPPER_STALL_TIME > 0 and abs(uload) >= UNCAPPER_STALL_LOAD:
                stall_since = now if stall_since is None else stall_since
                if now - stall_since >= UNCAPPER_STALL_TIME:
                    print(f"  uncapper load {uload} for {UNCAPPER_STALL_TIME} s: jammed")
                    outcome = "jammed"
                    break
            else:
                stall_since = None
            if last_u is not None:
                d = upos - last_u
                turned += unwrap(d)
            last_u = upos
            turns = abs(turned) / 4096
            if not CAP_DETECT:
                print(f"  uncapper turns {turns:.2f} / {CAP_TURNS}")
                if turns >= CAP_TURNS:
                    outcome = "turns"
                continue
            if probe is None:
                if now >= next_probe and turns >= MIN_CAP_TURNS:
                    tries += 1
                    probe = {"from": wpos, "began": now, "high_since": None}
                    move(ser, [WRIST_DOWN_ID], [wpos + PROBE_RANGE], speed=PROBE_SPEED, acc=ACC, watch=False)
                continue
            moved = wpos - probe["from"]
            print(f"  try {tries}: wrist moved {moved:+4d}  load {wload:+5d}  uncapper turns {turns:.2f}")
            if abs(wload) >= PROBE_LOAD:
                probe["high_since"] = now if probe["high_since"] is None else probe["high_since"]
            else:
                probe["high_since"] = None
            cap_on = probe["high_since"] is not None and now - probe["high_since"] >= PROBE_LOAD_TIME
            if not cap_on and moved >= LID_FREE_STEPS and abs(wload) < PROBE_LOAD:
                print(f"  try {tries}: moved {moved} up with load only {wload}: LID OFF")
                outcome = "lid off"
                break
            no_answer = now - probe["began"] > PROBE_RANGE / PROBE_SPEED + 1.0
            if cap_on or no_answer:
                print(f"  try {tries}: " + (f"load {wload} after moving {moved}: cap still on" if cap_on
                                            else f"only moved {moved} with low load: no answer") + ", back down")
                move(ser, [WRIST_DOWN_ID], [probe["from"]], speed=PROBE_SPEED, acc=ACC, watch=False)
                probe = None
                next_probe = now + PROBE_EVERY
    finally:
        print("uncapper: stopping")
        leave_velocity_mode(ser, [UNCAPPER_ID])

    if outcome == "lid off":
        release_cap(ser)
        up_then_push_down(ser, wpos)
        print(f"UNSCREW_CAP: lid off after {tries} tries, let go, up {LID_OFF_LIFT}, pushed down {PUSH_DOWN}")
        return True
    if outcome == "turns":
        release_cap(ser)
        if wpos is not None:
            up_then_push_down(ser, wpos)
        print(f"UNSCREW_CAP: {CAP_TURNS} turns done, let go, up {LID_OFF_LIFT}, pushed down {PUSH_DOWN}")
        return True
    if probe is not None:
        move(ser, [WRIST_DOWN_ID], [probe["from"]], speed=PROBE_SPEED, acc=ACC, watch=False)
    if outcome in ("timeout", "jammed"):
        why = "jammed" if outcome == "jammed" else f"after {CAP_TIMEOUT:.0f} s"
        print(f"UNSCREW_CAP: LID STILL ON ({why}, {tries} tries): keeping hold of it, going on")
        return True
    else:
        print("UNSCREW_CAP: stopped: rest of the sequence skipped")
    return False


def position_jog(ser):
    try:
        import msvcrt
    except ImportError:
        print("position jog reads single keypresses with msvcrt, which is Windows only")
        return
    m = read_regs(ser, 33, 1, ids=JOG_SERVOS)
    if m and any(ok and b[0] != 0 for b, ok in zip(m["data"], m["ok"])):
        print("some servos are not in position mode, switching them back first")
        leave_velocity_mode(ser, JOG_SERVOS)

    def ends(signs):
        return [hi if sign > 0 else lo for sign, (lo, hi) in zip(signs, POS_JOG_ENDS)]

    def hold():
        reply = read_positions(ser, ids=JOG_SERVOS) or read_positions(ser, ids=JOG_SERVOS)
        if not reply or not all(reply["ok"]):
            print("  WARNING: no position from every servo, can't hold; they keep going to the last goal")
            return
        move(ser, reply["ids"], reply["pos"], speed=list(POS_JOG_SPEED), acc=JOG_STOP_ACC)

    names = {k: " / ".join(f"{'max' if sign > 0 else 'min'} {e}" for sign, e in zip(signs, ends(signs)))
             for k, signs in JOG_KEYS.items()}
    print(f"position jog, servos {JOG_SERVOS}:")
    for k, v in names.items():
        print(f"  {k} = {v}")
    print("  space = stop and hold, Enter / Esc = stop and leave")
    try:
        while not stop_event.is_set():
            ch = msvcrt.getwch()
            if ch in ("\x00", "\xe0"):   # arrow / function keys send two characters
                msvcrt.getwch()
                continue
            if ch in ("\r", "\x1b"):
                break
            if ch == " ":
                print("stop")
                hold()
            elif ch.lower() in JOG_KEYS:
                print(f"{ch.lower()}: {names[ch.lower()]}")
                move(ser, list(JOG_SERVOS), ends(JOG_KEYS[ch.lower()]), speed=list(POS_JOG_SPEED), acc=POS_JOG_ACC)
            else:
                continue
            time.sleep(0.5)
            read_positions(ser, ids=JOG_SERVOS)
    finally:
        print("leaving position jog")
        hold()


def manual_check_config():
    for sid, name in MANUAL_NAMES.items():
        lo, hi = MANUAL_RANGE[sid]
        if not limits_for(sid)[0] <= lo < hi <= limits_for(sid)[1]:
            raise SystemExit(f"MANUAL_RANGE {name} {(lo, hi)} must be min < max inside its limits {limits_for(sid)}")
        if not 1 <= MANUAL_SPEED[sid] <= 3400 or MANUAL_DIRECTION[sid] not in (1, -1):
            raise SystemExit(f"manual mode {name}: MANUAL_SPEED must be 1..3400, MANUAL_DIRECTION 1 or -1")
    if not 0 <= MANUAL_ACC <= 254 or not 1 <= MANUAL_NUDGE <= 4095:
        raise SystemExit("MANUAL_ACC must be 0..254, MANUAL_NUDGE 1..4095")


def manual_key_reader():
    """-> function giving the set of manual-mode keys held right now. Windows reports keys typed in any window, so it
    returns None (nothing counts) while this terminal isn't the active window."""
    import ctypes
    user32 = ctypes.windll.user32
    terminal = user32.GetForegroundWindow()

    def keys_held():
        if user32.GetForegroundWindow() != terminal:
            return None
        return {k for k, code in MANUAL_KEY_CODES.items() if user32.GetAsyncKeyState(code) & 0x8000}
    return keys_held


def drop_typed_keys():
    """The keys held in manual mode were also typed into the terminal: don't let the prompt run them."""
    import msvcrt
    while msvcrt.kbhit():
        msvcrt.getwch()


def manual_hold(ser, ids):
    """Stop these servos where they are. Returns the ones that gave no position, so they couldn't be stopped."""
    reply = read_positions(ser, timeout=0.5, ids=ids)
    now = {sid: p for sid, p, ok in zip(reply["ids"], reply["pos"], reply["ok"]) if ok} if reply else {}
    if now:
        move(ser, list(now), list(now.values()), speed=SPEED, acc=JOG_STOP_ACC, watch=False)
    return [sid for sid in ids if sid not in now]


def manual_nudge(ser, sid, direction):
    reply = read_positions(ser, timeout=0.5, ids=[sid])
    if not reply or not reply["ok"][0]:
        print(f"  {MANUAL_NAMES[sid]}: no position reply, not nudged")
        return
    now = from_servo(sid, reply["pos"][0])
    step = direction * MANUAL_DIRECTION[sid] * MANUAL_NUDGE
    lo, hi = MANUAL_RANGE[sid]
    if (now >= hi and step > 0) or (now <= lo and step < 0):
        print(f"  {MANUAL_NAMES[sid]}: at {now}, the end of its MANUAL_RANGE {(lo, hi)}")
        return
    goal = min(now + step, hi) if step > 0 else max(now + step, lo)
    move(ser, [sid], [to_servo(sid, goal)], speed=MANUAL_SPEED[sid], acc=MANUAL_ACC)


def manual_mode(ser):
    global let_go_pressed
    try:
        keys_held = manual_key_reader()
    except (ImportError, AttributeError):
        print("manual mode asks Windows which keys are held, so it is Windows only")
        return
    moving = {}             # servo id -> direction it was last sent
    last_joint = None       # , and . nudge this one
    grip_thread = None      # G: grip_close, so the joints can still move (and stop) while it closes
    wait_release = True     # ignore the keys until all are up (the Enter after m, a freeze, another window)
    before = set()
    unanswered = set()      # warned about once: no position reply, so not stopped yet (it keeps trying)

    def gripping():
        return grip_thread is not None and grip_thread.is_alive()

    def stop_grip():
        global let_go_pressed
        if gripping():
            let_go_pressed = True   # grip_close gives up when it sees this
            grip_thread.join()
            let_go_pressed = False

    def stop(ids):
        missing = manual_hold(ser, ids)
        for sid in ids:
            if sid not in missing:
                moving.pop(sid, None)
                unanswered.discard(sid)
            elif sid not in unanswered:
                unanswered.add(sid)
                print(f"  WARNING {MANUAL_NAMES.get(sid, sid)}: no position reply, NOT stopped yet, trying again")

    print("MANUAL MODE (hold a key to move, let go to stop):")
    print("  arrows = shoulder / elbow, W S = wrist down, A D = wrist rotate, Q / E = gripper open / close")
    print("  F = open fully, G = grip, , / . = nudge the last joint moved, space = freeze everything, Esc = leave")
    teleop_active.set()     # no [esp32] line for every position read and ack
    let_go_pressed = False
    try:
        stop([sid for sid in MANUAL_NAMES if sid != GRIPPER_ID])
        while not stop_event.is_set():
            held = keys_held()
            drop_typed_keys()
            if held is None:
                if not wait_release:
                    print("  this terminal isn't the active window: stopped, keys ignored")
                wait_release = True
                held = set()
            elif not held:
                wait_release = False
            if "esc" in held and not wait_release:
                break
            if "space" in held and "space" not in before:
                print("  FREEZE (let go of every key to go on)")
                wait_release = True
                stop([sid for sid in ARM_IDS if sid != GRIPPER_ID])
                stop_grip()
                stop([GRIPPER_ID])
            pressed = set() if wait_release else held - before
            before = held
            wanted = {}
            for key in () if wait_release else held & set(MANUAL_HOLD_KEYS):
                sid, push = MANUAL_HOLD_KEYS[key]
                wanted[sid] = wanted.get(sid, 0) + push * MANUAL_DIRECTION[sid]
            wanted = {sid: direction for sid, direction in wanted.items() if direction}   # both ways at once = stop

            released = [sid for sid in moving if sid not in wanted]
            if released:
                stop(released)
            if pressed & {"f", "g"} or GRIPPER_ID in wanted:
                stop_grip()
            if pressed & {"f", "g"}:
                moving.pop(GRIPPER_ID, None)
                wanted.pop(GRIPPER_ID, None)
                last_joint = None if last_joint == GRIPPER_ID else last_joint
                if "f" in pressed:
                    move(ser, [GRIPPER_ID], [to_servo(GRIPPER_ID, GRIP_OPEN)], speed=GRIP_SPEED, acc=ACC)
                else:
                    grip_thread = threading.Thread(target=grip_close, args=(ser,), daemon=True)
                    grip_thread.start()
            start = [sid for sid, direction in wanted.items() if moving.get(sid) != direction]
            if start:
                last_joint = start[-1]
                print(f"  {', '.join(MANUAL_NAMES[sid] for sid in start)}")
                goals = [to_servo(sid, MANUAL_RANGE[sid][1 if wanted[sid] > 0 else 0]) for sid in start]
                move(ser, start, goals, speed=[MANUAL_SPEED[sid] for sid in start], acc=MANUAL_ACC)
                moving.update({sid: wanted[sid] for sid in start})
            for key in pressed & set(MANUAL_NUDGE_KEYS):
                if last_joint is None:
                    print("  nothing to nudge: move a joint first")
                elif last_joint not in moving:
                    manual_nudge(ser, last_joint, MANUAL_NUDGE_KEYS[key])
            time.sleep(MANUAL_POLL)
    finally:
        if moving:
            stop(list(moving))
        if moving:
            print(f"  WARNING: {[MANUAL_NAMES[sid] for sid in moving]} could not be stopped")
        if gripping():
            print("waiting for the grip to finish")
            grip_thread.join()
        while not stop_event.is_set() and keys_held():   # a held Esc would keep typing into the prompt
            time.sleep(MANUAL_POLL)
        drop_typed_keys()
        teleop_active.clear()
        print("left manual mode, holding here")


def check(step, name):
    if step is GRIP_UNTIL_HELD or step is UNSCREW_CAP or step is ARRIVED or step is SQUEEZE_HARD:
        return
    if is_alternate(step):
        for i, s in enumerate(step["alternate"]):
            check(s, f"{name} alternate({'first' if i == 0 else 'second'})")
        return
    if is_gripping_branch(step):
        check(step["then"], f"{name} if_gripping(then=...)")
        check(step["otherwise"], f"{name} if_gripping(otherwise=...)")
    elif is_branch(step):
        check(step["slim"], f"{name} if_slim(slim=...)")
        check(step["otherwise"], f"{name} if_slim(otherwise=...)")
    elif isinstance(step, dict):
        for field in ("pos", "speed", "acc"):
            val = step[field]
            if isinstance(val, list) and len(val) < len(ARM_IDS):
                raise SystemExit(f"{name}: '{field}' has {len(val)} values, ARM_IDS has {len(ARM_IDS)}")
        for p in first_n(step["pos"]):
            if isinstance(p, by) and not isinstance(p.amount, int):
                raise SystemExit(f"{name}: by() needs a whole number of steps, got {p.amount!r}")
    elif isinstance(step, list):
        for s in step:
            check(s, name)
    elif not isinstance(step, (int, float)):
        raise SystemExit(f"{name}: unknown step {step!r}")


REG_DUMP_END = 70
# Names follow the Feetech STS memory table
REG_NAMES = {0: "firmware major", 1: "firmware minor", 3: "servo version major", 4: "servo version minor",
             5: "ID", 6: "baud (0 = 1M)", 7: "return delay", 8: "status return level",
             9: "min angle L", 10: "min angle H", 11: "max angle L", 12: "max angle H",
             13: "max temperature (C)", 14: "max voltage (0.1 V)", 15: "min voltage (0.1 V)",
             16: "max torque L", 17: "max torque H", 18: "phase", 19: "unload conditions", 20: "LED alarm",
             21: "P", 22: "D", 23: "I", 24: "min startup force L", 25: "min startup force H",
             26: "CW dead zone", 27: "CCW dead zone", 28: "protection current L", 29: "protection current H",
             30: "angle resolution", 31: "offset L", 32: "offset H", 33: "mode", 34: "protective torque",
             35: "protection time", 36: "overload torque", 37: "speed P", 38: "overcurrent time", 39: "speed I",
             40: "torque", 41: "acc", 42: "goal L", 43: "goal H", 44: "goal time L", 45: "goal time H",
             46: "speed L", 47: "speed H", 48: "torque limit L", 49: "torque limit H", 55: "lock",
             56: "position L", 57: "position H", 58: "present speed L", 59: "present speed H",
             60: "present load L", 61: "present load H", 62: "voltage (0.1 V)", 63: "temperature (C)",
             64: "async write flag", 65: "status", 66: "moving", 69: "present current L", 70: "present current H"}
REG_DUMP_FILE = Path(__file__).with_name("reg_dump.json")


def dump_regs(ser):
    rows = {sid: [] for sid in ARM_IDS}
    for addr in range(0, REG_DUMP_END + 1, 16):
        m = read_regs(ser, addr, min(16, REG_DUMP_END + 1 - addr))
        if not m:
            print(f"no reply for registers {addr}+: dump stopped")
            return
        for sid, b, ok in zip(m["ids"], m["data"], m["ok"]):
            rows[sid] += list(b) if ok else [None] * len(b)
    print("reg  " + "".join(f"{f'servo {sid}':>11}" for sid in ARM_IDS) + "   name")
    for reg in range(REG_DUMP_END + 1):
        vals = [rows[sid][reg] for sid in ARM_IDS]
        diff = " *" if len(set(vals)) > 1 else "  "
        cells = "".join(f"{'--' if v is None else f'{v:3d} (0x{v:02X})':>11}" for v in vals)
        print(f"{reg:3d}{diff}{cells}   {REG_NAMES.get(reg, '')}")
    for sid in ARM_IDS:
        r = rows[sid]
        if None not in r[9:13]:
            print(f"servo {sid}: limits {signed_word(word(r, 9))}..{signed_word(word(r, 11))}, "
                  f"position {signed_word(word(r, 56)) if None not in r[56:58] else '--'}, "
                  f"mode {r[33]}, torque {r[40]}, lock {r[55]}")
    REG_DUMP_FILE.write_text(json.dumps({str(sid): rows[sid] for sid in ARM_IDS}))
    print(f"* = servos differ. Saved to {REG_DUMP_FILE}")


def print_help():
    print("keys: " + ", ".join(KEYS) + " = sequences, x = back to startup, r = read, t = teleop, l = limits/offsets, z = zero offsets, u = undo zeroing, k = built-in calibration (pose -> 2048), a = widen angle limits (until power-off), A = widen and SAVE, b = restore saved limits (permanent), v = velocity mode (i j k l, space = stop), f = position jog to the limit ends (i j k l, space = hold), m = manual mode (hold arrows / W A S D / Q E to move the joints, Esc = leave), d = dump registers 0-70 (read only), gc = close gripper until it grips, go = open gripper, g / h (or uc / uac) = spin the uncapper clockwise / anticlockwise (Enter = stop), q = quit")


def ensure_full_limits(ser):
    m = read_regs(ser, 9, 4)
    if not m or not all(m["ok"]):
        print("could not read the angle limits from every servo: left alone (press A to write them)")
        return
    wrong = [sid for sid, b in zip(m["ids"], m["data"])
             if list(b) != limit_bytes(limits_for(sid)[0]) + limit_bytes(limits_for(sid)[1])]
    if not wrong:
        print("angle limits: all servos already set (" + ", ".join(
            f"{sid}: {limits_for(sid)[0]}..{limits_for(sid)[1]}" for sid in m["ids"]) + ")")
        return
    print("angle limits: saving " + ", ".join(
        f"servo {sid} -> {limits_for(sid)[0]}..{limits_for(sid)[1]}" for sid in wrong))
    widen_limits(ser, persist=True)


def main():
    for key, seq in KEYS.items():
        if key in ("x", "r", "t", "l", "z", "u", "k", "a", "A", "b", "v", "f", "m", "d", "gc", "go", "g", "h", "uc", "uac", "q"):
            raise SystemExit(f"KEYS uses '{key}', which is a built-in key")
        check(seq, f"KEYS['{key}']")
    manual_check_config()
    if not min(GRIP_OPEN, GRIP_CLOSED) < SLIM_BLOCK_POS < max(GRIP_OPEN, GRIP_CLOSED):
        raise SystemExit(f"SLIM_BLOCK_POS {SLIM_BLOCK_POS} must be between GRIP_OPEN and GRIP_CLOSED")
    if len(JOG_SPEED) != len(JOG_SERVOS) or any(len(signs) != len(JOG_SERVOS) for signs in JOG_KEYS.values()):
        raise SystemExit(f"JOG_SPEED and every JOG_KEYS entry need {len(JOG_SERVOS)} values, one per JOG_SERVOS")
    if len(POS_JOG_ENDS) != len(JOG_SERVOS) or len(POS_JOG_SPEED) != len(JOG_SERVOS):
        raise SystemExit(f"POS_JOG_ENDS and POS_JOG_SPEED need {len(JOG_SERVOS)} entries, one per JOG_SERVOS")
    for sid, (lo, hi) in zip(JOG_SERVOS, POS_JOG_ENDS):
        if not limits_for(sid)[0] <= lo < hi <= limits_for(sid)[1]:
            raise SystemExit(f"POS_JOG_ENDS ({lo}, {hi}) for servo {sid} must be min < max inside its limits "
                             f"{limits_for(sid)}")
    if not all(0 <= sp <= 3400 for sp in POS_JOG_SPEED) or not 0 <= POS_JOG_ACC <= 254:
        raise SystemExit("POS_JOG_SPEED must be 0..3400, POS_JOG_ACC 0..254")
    if not all(0 <= sp <= 3400 for sp in JOG_SPEED) or not 0 <= JOG_ACC <= 254 or not 0 <= JOG_STOP_ACC <= 254:
        raise SystemExit("JOG_SPEED must be 0..3400, JOG_ACC / JOG_STOP_ACC 0..254")
    if not 1 <= STALL_LOAD <= 1023 or not 0 <= STALL_TIME <= 65 or not 1 <= STALL_PROGRESS <= 4095:
        raise SystemExit("STALL_LOAD must be 1..1023, STALL_TIME 0..65 s, STALL_PROGRESS 1..4095")
    if not -3400 <= UNCAPPER_SPEED <= 3400 or not 0 <= UNCAPPER_ACC <= 254:
        raise SystemExit("UNCAPPER_SPEED must be -3400..3400, UNCAPPER_ACC 0..254")
    if UNSCREW_DIRECTION not in (1, -1):
        raise SystemExit("UNSCREW_DIRECTION must be 1 (g's way) or -1 (h's way)")
    if not 0 < LID_FREE_STEPS < PROBE_RANGE:
        raise SystemExit(f"LID_FREE_STEPS ({LID_FREE_STEPS}) must be above 0 and below PROBE_RANGE ({PROBE_RANGE})")
    if not 0 < PROBE_SPEED <= 3400 or not 0 < WRIST_SPEED <= 3400 or not 1 <= PROBE_LOAD <= 1023:
        raise SystemExit("PROBE_SPEED / WRIST_SPEED must be 1..3400, PROBE_LOAD 1..1023")
    if MIN_CAP_TURNS < 0 or RELEASE_TURNS < 0 or RELEASE_TIMEOUT <= 0:
        raise SystemExit("MIN_CAP_TURNS / RELEASE_TURNS can't be negative, RELEASE_TIMEOUT must be above 0")
    if not 1 <= UNCAPPER_STALL_LOAD <= 1023 or UNCAPPER_STALL_TIME < 0:
        raise SystemExit("UNCAPPER_STALL_LOAD must be 1..1023, UNCAPPER_STALL_TIME can't be negative")
    if PROBE_EVERY < 0 or PROBE_LOAD_TIME < 0 or CAP_TURNS <= 0 or CAP_TIMEOUT <= 0 or PUSH_DOWN < 0 or LID_OFF_LIFT < 0:
        raise SystemExit("PROBE_EVERY / PROBE_LOAD_TIME / PUSH_DOWN / LID_OFF_LIFT can't be negative, "
                         "CAP_TURNS / CAP_TIMEOUT must be above 0")

    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.2)
    print(f"Connected to {SERIAL_PORT} @ {BAUD_RATE}")
    threading.Thread(target=reader, args=(ser,), daemon=True).start()

    if not ready_event.wait(3.0):
        print("no 'ready' from the ESP32 (it may not have reset), continuing")

    print("position offsets (read only):")
    show_offsets(ser)
    raw = [sid for sid in ARM_IDS if sid in RAW_SERVOS]
    if raw:
        print(f"RAW_SERVOS {raw}: making sure their offset is 0")
        clear_offsets(ser, ids=raw)
    check_modes(ser)
    ensure_full_limits(ser)

    reply = read_positions(ser)
    if reply:
        for sid, p, ok in zip(reply["ids"], reply["pos"], reply["ok"]):
            if ok:
                start_pos[sid] = p
                if sid in START_RELATIVE:
                    start_ref[sid] = p
            else:
                print(f"servo {sid} did not reply; x will skip it")
    print(f"startup position: {start_pos}")
    for sid in START_RELATIVE:
        if sid in start_ref:
            print(f"servo {sid}: startup {start_ref[sid]} counts as {START_RELATIVE[sid]} (its poses are steps from here)")
        else:
            print(f"WARNING servo {sid}: no startup position, its poses will be skipped (restart to read it again)")
    print_help()

    try:
        while not stop_event.is_set():
            key = input("> ").strip()
            if key == "q":
                break
            elif key in KEYS:
                run_sequence(ser, KEYS[key])
            elif key == "x":
                if start_pos:
                    move(ser, list(start_pos.keys()), list(start_pos.values()))
                else:
                    print("no startup position recorded")
            elif key == "v":
                velocity_mode(ser)
            elif key == "f":
                position_jog(ser)
            elif key == "m":
                manual_mode(ser)
            elif key == "r":
                read_positions(ser)
            elif key == "t":
                teleop(ser)
            elif key == "d":
                dump_regs(ser)
            elif key in ("g", "h", "uc", "uac"):
                uncapper_spin(ser, 1 if key in ("g", "uc") else -1)
            elif key == "gc":
                grip_close(ser)
            elif key == "go":
                if to_servo(GRIPPER_ID, GRIP_OPEN) is not None:
                    move(ser, [GRIPPER_ID], [to_servo(GRIPPER_ID, GRIP_OPEN)], speed=GRIP_SPEED, acc=ACC)
            elif key == "l":
                show_limits(ser)
            elif key in ("a", "A", "b"):
                targets = ", ".join(f"servo {sid} {limits_for(sid)[0]}..{limits_for(sid)[1]}" for sid in ARM_IDS)
                what = {"a": f"set the angle limits ({targets}) until the servos lose power",
                        "A": f"SAVE the angle limits ({targets}) (kept after power-off; b undoes it)",
                        "b": f"write back the limits saved in {LIMITS_BACKUP.name}, permanently"}[key]
                if input(f"this will {what}. type y to confirm: ").strip().lower() != "y":
                    print("cancelled")
                    continue
                if key == "b":
                    restore_limits(ser)
                else:
                    widen_limits(ser, persist=(key == "A"))
            elif key in ("z", "u", "k"):
                what = {"z": f"make the current pose read {ZERO_TARGET} on every servo",
                        "u": "set every offset back to 0 (raw positions)",
                        "k": "run the servos' built-in calibration (current pose becomes ~2048, turn count cleared)"}[key]
                if input(f"this will {what}, saved in the servos. type y to confirm: ").strip().lower() != "y":
                    print("cancelled")
                    continue
                before = read_start_relative(ser)
                if key == "z":
                    zero_offsets(ser)
                elif key == "u":
                    clear_offsets(ser)
                else:
                    calibrate(ser)
                keep_start_through(ser, before)
                reply = read_positions(ser)
                if reply:
                    start_pos.clear()
                    start_pos.update({sid: p for sid, p, ok in zip(reply["ids"], reply["pos"], reply["ok"]) if ok})
            elif key:
                print_help()
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        stop_event.set()
        time.sleep(0.3)
        ser.close()
        print("closed")


if __name__ == "__main__":
    main()
