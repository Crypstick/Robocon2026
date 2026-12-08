from XInput import *
import serial
import json
import ast
import time
import math
import threading
import rerun as rr
import logging
import os
import random
from pathlib import Path
from rerun.encodings import Angle, RotationAxisAngle

import protocol as proto   # binary messages (src/protocol.py, mirrors lib/protocol/protocol.h); needs src/pc_master

stop_event = threading.Event()

# --- Serial config ---
SERIAL_PORT = "COM9"  
BAUD_RATE   = 115200
POLL_RATE   = 0.02    # set to 50 hz rn, just f = 1/number

# --- Simulator: with ROBOCON_SIM=1 set, talk to sim/run.py over TCP instead of SERIAL_PORT (same packets) --- #
SIM = os.environ.get("ROBOCON_SIM") == "1"
SIM_URL = "socket://127.0.0.1:5760"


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
rr.init("Robocon2026")
rr.spawn(connect=False)   # start the viewer, then stream to it and to the file at the same time
if RRD_PATH.exists():
    RRD_PATH.replace(RRD_PATH.with_name("data_prev.rrd"))   # keep the previous run once
rr.set_sinks(rr.GrpcSink(), rr.FileSink(str(RRD_PATH)))
print(f"recording to {RRD_PATH}")
startTime = time.time()

# --- Robot Variables ---
MAX_TRANS_SPEED = 5
MAX_ROT_SPEED = 3
KP = 0.01
KI = 1
KD = 0

# every pos/speed/acc list follows this order (max ARM_MAX_SERVOS)
GRIPPER_ID = 1          # same IDs and order as arm_control.py, so poses copy across unchanged
ELBOW_ID = 20
SHOULDER_ID = 9
WRIST_ROTATE_ID = 11
WRIST_DOWN_ID = 6
UNCAPPER_ID = 22
ARM_IDS = [GRIPPER_ID, ELBOW_ID, SHOULDER_ID, WRIST_ROTATE_ID, WRIST_DOWN_ID, UNCAPPER_ID]
ARM_ACC = 200                  # default acceleration when a pose gives none (0..254)
ARM_SPEED = 1000              # default speed when a pose gives none (steps/s)
ARM_LIMITS = (-30719, 30719) #register map stuff to allow multiturn. Poses are checked against this for servos
                             # not in SERVO_LIMITS; it is NOT written to the servos.
# Angle limits saved in the servos, per ID: only the servos listed here get written (the robot reads each one's
# limits and saves only if they differ). Servos left out keep whatever limits they have stored now.
# e.g. {WRIST_ROTATE_ID: (0, 4095)} = one turn for the wrist; {ELBOW_ID: (-30719, 30719)} = multi-turn elbow only.
SERVO_LIMITS = {}
ARM_CONFIG_PERIOD = 1.0       # seconds between config resends (a rebooted slave picks it up within this)
ARM_MAX_SERVOS = proto.ARM_MAX   # slave capacity (ARM_MAX in protocol.h)

# --- Gripper (servo GRIPPER_ID). GRIP closes towards GRIP_CLOSED while the robot reads the gripper's load
# (registers 60-61). Once |load| stays at or above GRIP_LOAD for GRIP_LOAD_TIME it keeps pushing towards
# GRIP_CLOSED with its torque limit set to the load it gripped with (the average over that time, capped at
# GRIP_HOLD_MAX): if a bump or the arm moving shakes it open, it pushes back with the same force. The next gripper
# move puts the full torque back. Reaching GRIP_CLOSED means nothing was grabbed. The load is plotted under
# robot/grip/load: close it on nothing and on an object once, and pick GRIP_LOAD between the two. --- #
GRIP_OPEN = 1000        # set these two to the gripper's real ends
GRIP_CLOSED = 2850      # fully closed with nothing in it
GRIP_SPEED = 3000
GRIP_LOAD = 600         # |load| that counts as gripping (1..1023)
GRIP_LOAD_TIME = 0.15   # seconds the load must stay high (ignores the spike when it starts moving)
GRIP_HOLD_MAX = 800     # cap on the hold torque, 0..1000 (1000 = full stall torque: hot servo)
GRIP_TIMEOUT = 5.0      # seconds before it gives up and holds where it is
SLIM_BLOCK_POS = 2500   # gripper stopped past this (towards GRIP_CLOSED) on its last grip = slim wooden block.
                        # Every grip prints / plots where it stopped (robot/grip/pos): set this between the
                        # stop on a normal block and the stop on a slim one.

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
ROBOT_RELATIVE_AT_START = False

robot_relative = ROBOT_RELATIVE_AT_START
drive_mode_prev = False
robot_yaw = 0.0


def pose(pos, speed=None, acc=None):
    """Arm pose: lists in ARM_IDS order (None = leave that servo alone), or one number for every servo.
    4096 steps = one full revolution."""
    return {"pos": pos, "speed": ARM_SPEED if speed is None else speed, "acc": ARM_ACC if acc is None else acc}


def gripper_pose(position, speed=None, acc=None):
    """Move only the gripper to `position` (a gripper step: runs in the gripper lane)."""
    return {"gripper": position, "speed": GRIP_SPEED if speed is None else speed,
            "acc": ARM_ACC if acc is None else acc, "grip": False}


def grip(speed=None, acc=None, wait=False):
    """Close towards GRIP_CLOSED until it grips, then keep squeezing (a gripper step: runs in the gripper lane).
    wait=True: inside a sequence, the sequence waits until it has gripped (see GRIP_UNTIL_HELD)."""
    return dict(gripper_pose(GRIP_CLOSED, speed, acc), grip=True, wait=wait)


# --- Poses (same as arm_control.py; lists in ARM_IDS order, None = leave that servo alone).
# An arm pose that sets the gripper too overrides it (it interrupts a GRIP / OPEN and ends a grip's squeeze). --- #
#             gripper elbow shoulder wrist_rot wrist_down uncapper
HOME    = pose([1012,  1412,   1178,    3300, 575, None],    speed=[400, 1040, 1000, 4000, 2000, 500])
LIFT    = pose([None, 2400, None, None, 830, None], speed=[0,6000,1500,0, 300, 0]) #2.0:1.00 ratioR
ROTATE_TO_BASKET = pose([None, None, 8000, None, None, None], speed=[0,500,4095,0, 300, 0]) #2.0:1.00 ratioR
TO_UNCAPPER = pose([None, 2430, 3900, 3300, 1050, None], speed=[1905,500,3915,0, 0, 0]) #127:493:261 rtio
TO_BASKET = pose([None, 1900, 360, None, 2780, None], speed=[1905,6945,4095,0, 0, 0]) #127:493:261 rtio
TO_BOX = pose([None, 1860, -187, None, 565, None], speed=[1905,6945,4095,0, 0, 0])  # straight ahead over a bin, 11 cm past the bumper (fitted in the sim: re-teach on the robot)
REVERSE_SHOULDER = pose([None, None, 1178, None, 404, None], speed=[0,1500,8000,0, 1000, 0]) #2.0:1.00 ratio
REVERSE_LIFT = pose([None, 1412, 100, None, 404, None], speed=[0,1500,8000,0, 1000, 0])
RELEASE = pose([1000, None, None, None, None, None], speed=[4095, 0,0,0,0,0])

# --- Gripper steps (on a button, or inside a sequence). GRIP and OPEN never make a sequence wait.
# GRIP_UNTIL_HELD in a sequence: closes until it grips, keeps squeezing with that force, and the sequence only goes
# on once the robot reports it gripped. If it grips nothing (closed fully, timed out, no reply, or OPEN pressed) the
# rest of the sequence is skipped. Poses after it should leave the gripper None, or they end the squeeze. --- #
GRIP = grip()
OPEN = gripper_pose(GRIP_OPEN)
GRIP_UNTIL_HELD = grip(wait=True)


def if_slim(slim, otherwise):
    """Sequence step that picks a branch when it is reached: `slim` if the gripper's last grip stopped past
    SLIM_BLOCK_POS (a slim wooden block), else `otherwise`. Either can be a pose, a sequence, or [] (nothing).
    If the gripper has moved since its last grip, it counts as not slim."""
    return {"if_slim": True, "slim": slim, "otherwise": otherwise}


# --- Sequences: lists of poses, waits and GRIP_UNTIL_HELD --- #
PICK_UP = [LIFT,0.5, if_slim(slim=[], otherwise=TO_UNCAPPER)]   # slim block: just lift it
PUT_DOWN = [REVERSE_SHOULDER, 1.0, REVERSE_LIFT, HOME]
PICK_BASKET = [LIFT, ROTATE_TO_BASKET]   # as arm_control.py: swing over the basket, then GRIP
PUT_INTO_BOX = [TO_BOX]
PICK_AND_PLACE = [PICK_UP, 1.0, PUT_DOWN]   # sequences can contain other sequences

# --- Button / trigger -> macro (a pose, a gripper step, or a sequence). One press or trigger tap runs it to the
# end. GRIP / OPEN on their own run in the gripper lane, everything else in the arm lane: the two lanes run at
# the same time, a new press in a lane replaces what that lane is running, and only the e-stop stops both. --- #
BUTTON_MACROS = {
    "LEFT_TRIGGER":   PICK_UP,
    "RIGHT_TRIGGER":  PUT_DOWN,
    "A":              PICK_BASKET,
    "B":              PUT_INTO_BOX,
    "RIGHT_SHOULDER": GRIP,
    "LEFT_SHOULDER":  OPEN,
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
arm_acked_n = None
arm_config_time = 0.0
tx_seq = 0
frame_reader = proto.FrameReader()
arm_estop_held = False
arm_estopped = False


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


def is_gripper_step(step):
    return isinstance(step, dict) and "gripper" in step


def is_branch(step):
    return isinstance(step, dict) and "if_slim" in step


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
            arm_check(s["slim"], f"{name} if_slim(slim=...)")
            arm_check(s["otherwise"], f"{name} if_slim(otherwise=...)")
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
            if p is not None and not lo <= p <= hi:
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
    if not 0 <= TRIGGER_RELEASED < TRIGGER_PRESSED <= 1:
        raise SystemExit("need 0 <= TRIGGER_RELEASED < TRIGGER_PRESSED <= 1")


def is_macro(value):
    if isinstance(value, dict):
        return "pos" in value or "gripper" in value or "if_slim" in value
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
    return proto.arm_config_record(ARM_IDS, [SERVO_LIMITS.get(sid) for sid in ARM_IDS], KP, KI, KD, grip_cfg)


def arm_target_record():
    if arm_target.get("stop"):
        return proto.arm_target_record(arm_target["n"], stop=True, stop_mask=arm_target.get("mask", 0))
    return proto.arm_target_record(arm_target["n"], arm_target["p"], arm_target["s"], arm_target["a"],
                                   grip=arm_target.get("grip", False))


def arm_check_packet_size():
    global arm_target
    saved = arm_target
    arm_target = {"n": 1, "p": [0] * len(ARM_IDS), "s": [0] * len(ARM_IDS), "a": [0] * len(ARM_IDS)}
    size = len(proto.encode_packet(0, [proto.cmd_record(0, 0, 0), arm_target_record(), arm_config_record()]))
    arm_target = saved
    if size > proto.MAX_PACKET:
        raise SystemExit(f"worst-case packet is {size} B, over {proto.MAX_PACKET}")


# --- sending targets: one in flight at a time, at most one queued per lane --- #
def arm_send(target):
    global arm_n, arm_target
    arm_n = arm_n % 65535 + 1
    arm_target = dict(target, n=arm_n)
    if target.get("wait") and arm_grip_wait is not None and arm_grip_wait["n"] is None:
        arm_grip_wait["n"] = arm_n
    t = arm_target
    if t.get("stop"):
        mask = t["mask"]
        print(f"arm n={arm_n}: {'hold servos ' + str([s for i, s in enumerate(ARM_IDS) if mask >> i & 1]) if mask else 'E-STOP'}")
    else:
        print(f"arm n={arm_n} {t['lane']}{' GRIP' if t['grip'] else ''}: pos {t['p']} speed {t['s']} acc {t['a']}")


def arm_queue_target(target):
    if not arm_queue and (arm_target is None or arm_acked_n == arm_target["n"]):
        arm_send(target)
        return
    arm_queue[:] = [t for t in arm_queue if t.get("lane") != target.get("lane")]
    arm_queue.append(target)


def arm_send_queued():
    if arm_queue and (arm_target is None or arm_acked_n == arm_target["n"]):
        arm_send(arm_queue.pop(0))


def arm_set_target(pos, speed, acc, lane, grip=False, wait=False):
    arm_queue_target({"p": list(pos), "s": [arm_clamp_speed(sp) for sp in speed], "a": list(acc),
                      "grip": grip, "lane": lane, "wait": wait})


def run_step(step):
    if is_gripper_step(step):
        pos = [step["gripper"] if sid == GRIPPER_ID else None for sid in ARM_IDS]
        arm_set_target(pos, arm_first_n(step["speed"]), arm_first_n(step["acc"]), "gripper", step["grip"],
                       step.get("wait", False))
    else:
        arm_set_target(arm_first_n(step["pos"]), arm_first_n(step["speed"]), arm_first_n(step["acc"]), "arm")


def arm_start(sequence, now):
    global arm_steps, arm_index, arm_next_time, arm_grip_wait
    arm_steps = arm_flatten(sequence, [])
    arm_index = 0
    arm_next_time = now
    arm_grip_wait = None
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
    if state == proto.GRIP_GRIPPED:
        print(f"arm: {arm_macro_name}: gripped, going on")
        return False
    why = proto.GRIP_STATES.get(state, state) if w["acked"] else "the robot never took the grip"
    if state == proto.GRIP_CLOSING:
        why = "no grip result from the robot"
    log_event(f"arm: {arm_macro_name}: nothing gripped ({why}): rest of the sequence skipped", rr.TextLogLevel.WARN)
    arm_cancel_sequence()
    return True


def arm_tick(now):
    global arm_index, arm_next_time, arm_grip_wait
    while arm_index < len(arm_steps) and now >= arm_next_time and not arm_grip_waiting(now):
        step = arm_steps[arm_index]
        arm_index += 1
        if is_branch(step):
            arm_steps[arm_index:arm_index] = arm_flatten(arm_branch(step), [])
        elif isinstance(step, dict):
            if step.get("wait"):
                arm_grip_wait = {"n": None, "acked": False, "start": now}
            run_step(step)
        else:
            arm_next_time = now + step


def gripper_holds_slim_block():
    if last_grip_pos is None:
        return False
    closes_up = GRIP_CLOSED > GRIP_OPEN
    return last_grip_pos >= SLIM_BLOCK_POS if closes_up else last_grip_pos <= SLIM_BLOCK_POS


def arm_branch(step):
    slim = gripper_holds_slim_block()
    where = "gripper moved since its last grip" if last_grip_pos is None else f"last grip stopped at {last_grip_pos}"
    print(f"arm: {arm_macro_name}: {'slim block' if slim else 'not a slim block'} ({where}, "
          f"SLIM_BLOCK_POS {SLIM_BLOCK_POS})")
    return step["slim"] if slim else step["otherwise"]


def arm_cancel_sequence():
    global arm_steps, arm_index, arm_grip_wait
    arm_steps = []
    arm_index = 0
    arm_grip_wait = None


def arm_estop():
    arm_cancel_sequence()
    arm_queue.clear()
    arm_send({"stop": 1, "mask": 0})


def arm_run_macro(name, macro, now):
    global arm_macro_name
    macro_name = next((k for k, v in globals().items() if k.isupper() and v is macro), name)
    if is_gripper_step(macro):
        print(f"gripper: {name} -> {macro_name}")
        run_step(macro)
    else:
        print(f"arm: {name} -> {macro_name}")
        arm_macro_name = macro_name
        arm_start(macro, now)


def arm_inputs(buttons, left_trigger, right_trigger, now):
    global arm_estop_held, arm_estopped
    pressed = {name: buttons[name] and not arm_prev_buttons.get(name, False) for name in buttons}
    arm_prev_buttons.update(buttons)
    for name, value in zip(TRIGGERS, (left_trigger, right_trigger)):
        pressed[name] = trigger_armed[name] and value >= TRIGGER_PRESSED
        if pressed[name]:
            trigger_armed[name] = False
        elif value < TRIGGER_RELEASED:
            trigger_armed[name] = True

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

    for name, macro in BUTTON_MACROS.items():
        if pressed[name]:
            arm_run_macro(name, macro, now)


arm_check_config()
arm_check_packet_size()
arm_check_macros()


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
    transAngle = round(directionalTrig(leftX, leftY, 45)[1], 3)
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

    if buttons[ZERO_YAW_BUTTON]:
        set_vibration(0, 200, 200)

    now = time.time()
    arm_inputs(buttons, triggers[0], triggers[1], now)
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


def normalise(value, min, max):
    return (value-(min))/(max-min)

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
last_arm_missing = None
last_odrv_silent = None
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
    rr.log("robot/grip/load", rr.Scalars(d["gripLoad"]))
    rr.log("robot/grip/state", rr.Scalars(d["gripState"]))
    if d["gripPos"] is not None:
        rr.log("robot/grip/pos", rr.Scalars(d["gripPos"]))
    last_grip_pos = d["gripPos"]
    if d["gripState"] != last_grip_state:
        if last_grip_state is not None:
            stop = "" if d["gripPos"] is None else f", stopped at {d['gripPos']}"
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
                robot_yaw = robotDict["hdg"][1]
                if PRINT_TELEMETRY:
                    print(robotDict["odrv1-speed"])
                rrRobotLogs(robotDict)
                rr.log("robot/imu/i2c_err", rr.Scalars(robotDict["imuErr"]))
                if robotDict["imuErr"] != last_imu_err:
                    last_imu_err = robotDict["imuErr"]
                    msg = f"IMU I2C: {IMU_ERR_NAMES.get(last_imu_err, last_imu_err)}"
                    print(msg)
                    rr.log("logs", rr.TextLog(msg, level=rr.TextLogLevel.WARN if last_imu_err else rr.TextLogLevel.INFO))
                if first_telem_time is None:
                    first_telem_time = time.time()
                log_robot_boot(robotDict)
                log_can(robotDict)
                log_odrv_silent(robotDict)
                log_grip(robotDict)
                log_arm_servos(robotDict)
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