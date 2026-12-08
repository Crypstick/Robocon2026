import json
import threading
import time

from pathlib import Path

import serial

# --- Config --- #
SERIAL_PORT = "COM9"
BAUD_RATE = 115200

# every pos/speed/acc list below follows this order
GRIPPER_ID = 1
SHOULDER_ID = 9
ELBOW_ID = 20
WRIST_ROTATE_ID = 11 #UPPER LIMIT 3858, LOWER LIMIT ... USE SPEED -800 FOR ONE AND 800 FOR THE OTHER
WRIST_DOWN_ID = 6
UNCAPPER_ID = 22
ARM_IDS = [GRIPPER_ID,ELBOW_ID,SHOULDER_ID, WRIST_ROTATE_ID, WRIST_DOWN_ID, UNCAPPER_ID]

#ARM_IDS = [1]
ACC = 0        #  0 to 254, used when a pose gives none
SPEED = 600   # default speed (steps/s, -3400..3400), used when a pose gives none and for x
# Zeroing only happens when you press z. The offset is saved in each servo, so every later run reads the
# same numbers; startup only reads and reports the offsets, it never writes them.
ZERO_TARGET = 0         # what the current pose reads after z: one number, or one per ARM_IDS entry.
                        # 0 puts each servo at the bottom of its 0-4095 limit; 2048 leaves room both ways.
TELEOP_INTERVAL = 0.5  # seconds between position prints in teleop (t)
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

def pose(pos, speed=None, acc=None):
    """One target, lists in arm order (the order of the full arm's ARM_IDS). 4096 steps per turn, 2048 = 180 deg.
    If ARM_IDS has fewer servos than a list, only the first len(ARM_IDS) entries are used (e.g. 2 bench servos
    get the first 2 values). speed / acc: one number for all, or a list in the same order."""
    return {"pos": pos, "speed": SPEED if speed is None else speed, "acc": ACC if acc is None else acc}

#WRIST ROTATE NEED HARDWARE FIX. 

# --- Poses ---  ARM_IDS = [GRIPPER_ID,ELBOW_ID,SHOULDER_ID, WRIST_ROTATE_ID, WRIST_DOWN_ID, UNCAPPER_ID] #
HOME    = pose([1050,  3350,   50,    892, 1543, None],    speed=[400, 1040, 1000, 4000, 2000, 500])
#LIFT    = pose([None, 1771, 433, None], speed=[0,1040,1000,0]) #1.04:1.00 ratio
LIFT    = pose([None, 2400, None, None, 1587 , None], speed=[0,6000,1500,0, 300, 0]) #2.0:1.00 ratioR
ROTATE_TO_BASKET = pose([None, None, 8000, None, None, None], speed=[0,500,4095,0, 300, 0]) #2.0:1.00 ratioR
TO_UNCAPPER = pose([None, 2400, 2760, 873, 1803, None], speed=[1905,500,3915,0, 0, 0]) #127:493:261 rtio
TO_UNCAPPER_2 = pose([None, 2440, 2760, 896, 1465, None], speed=[1905,500,3915,0, 0, 0]) #127:493:261 rtio
TO_BASKET = pose([None, 1900, 360, None, 2780, None], speed=[1905,6945,4095,0, 0, 0]) #127:493:261 rtio

TO_BOX = pose([None, 1600, 360, None, 2200, None], speed=[1905,6945,4095,0, 0, 0]) #127:493:261 rtio

REVERSE_SHOULDER = pose([None, None, 50, None, 404, None], speed=[0,1500,8000,0, 1000, 0]) #2.0:1.00 ratio
REVERSE_LIFT = pose([None, 2400, 50, None, 404, None], speed=[0,1500,8000,0, 1000, 0]) 

RELEASE = pose([1000, None, None, None, None, None], speed=[4095, 0,0,0,0,0])

ARMTESTPOSE2   = pose([None, None, None, None, None, None], speed=1500)
ARMTESTPOSE1   = pose([None, None, None, None, None, None], speed=1500)

# In a sequence: close the gripper until it grips (same as gc), keep squeezing with that force, then go on to
# the next step. If nothing is gripped (reached GRIP_CLOSED, timed out, no reply) the rest of the sequence is
# skipped. Poses after it should leave the gripper None: a pose that moves the gripper ends the squeeze.
GRIP_UNTIL_HELD = {"grip_until_held": True}


def if_slim(slim, otherwise):
    """Sequence step that picks a branch when it is reached: `slim` if the gripper's last grip (gc or
    GRIP_UNTIL_HELD) stopped past SLIM_BLOCK_POS (a slim wooden block), else `otherwise`. Either can be a pose,
    a sequence, or [] (nothing). If the gripper has moved since its last grip, it counts as not slim."""
    return {"if_slim": True, "slim": slim, "otherwise": otherwise}


# --- Sequences: lists of poses, waits and GRIP_UNTIL_HELD --- #
#PICK_UP = [LIFT,0.5, if_slim(slim=[], otherwise=TO_UNCAPPER)]   # slim block: just lift it

PICK_UP = [LIFT, 1.0, TO_UNCAPPER]

PUT_DOWN = [REVERSE_SHOULDER, 1.0, REVERSE_LIFT, HOME]
PICK_BASKET = [LIFT, ROTATE_TO_BASKET]
PUT_INTO_BOX = [TO_BOX]
PICK_AND_PLACE = [PICK_UP, 1.0, PUT_DOWN]   # sequences can contain other sequences
ARMTEST2 = [ARMTESTPOSE2]
ARMTEST1 = [ARMTESTPOSE1]
GRIP = [-230, 1200]

# --- Gripper: gc closes until |load| >= GRIP_LOAD for GRIP_LOAD_TIME, then squeezes with that load (capped at
# GRIP_HOLD_MAX) until the gripper next moves. Each reading is printed: close it on nothing and on an object
# once, and pick GRIP_LOAD between the two. --- #
GRIP_OPEN = 1050        # set these two to the gripper's real ends
GRIP_CLOSED = 2850      # fully closed with nothing in it
GRIP_SPEED = 3000
GRIP_LOAD = 600         # |load| that counts as gripping
GRIP_LOAD_TIME = 0.15   # seconds the load must stay high (ignores the spike when it starts moving)
GRIP_HOLD_MAX = 800     # cap on the hold torque, 0..1000 (1000 = full stall torque: hot servo)
GRIP_TIMEOUT = 5.0      # seconds before it gives up and holds where it is
SLIM_BLOCK_POS = 2500   # gripper stopped past this (towards GRIP_CLOSED) on its last grip = slim wooden block.
                        # Every grip prints where it stopped: set this between the stop on a normal block and
                        # the stop on a slim one.



# --- g: i j k l spin JOG_SERVOS (first, second), space = stop, Enter / Esc = leave (always leave this way:
# the mode is saved in the servo). --- #
JOG_SERVOS = [9,1]
# --- uc = clockwise, uac = anticlockwise, until Enter. If uc turns it anticlockwise, make UNCAPPER_SPEED negative. --- #
UNCAPPER_SPEED = 1500        # steps/s, -3400..3400
UNCAPPER_ACC = 50            # while speeding up (units of 100 steps/s^2); stopping uses JOG_STOP_ACC
JOG_SPEED = [3400, 3400]     # steps/s for each, 0..3400
JOG_ACC = 50               # while speeding up (units of 100 steps/s^2)
JOG_STOP_ACC = 250         # braking on stop
JOG_KEYS = {
    "i": (+1, +1),   # both positive
    "j": (-1, -1),   # both negative
    "k": (+1, -1),   # first positive, second negative
    "l": (-1, +1),   # first negative, second positive
}

# --- f: same keys as g, but each sends JOG_SERVOS to an end of POS_JOG_ENDS (+1 = max, -1 = min).
# Narrow these to the joint's real travel before using it on the arm. --- #
POS_JOG_ENDS = [(0, 4095), (0, 4095)]   # one turn
POS_JOG_SPEED = [3400, 3400]   # steps/s for each, 0..3400
POS_JOG_ACC = 20

# --- keybinds (a single pose works too) --- #
KEYS = {
    "w": PICK_UP,
    "s": PUT_DOWN,
    "p": PICK_BASKET,
    "ar": ARMTEST1,
    "acr": ARMTEST2,
    # "o": ROTATE_BACK,
    "h": HOME,
    # "c": ARMTEST1,
    # "v": ARMTEST2,
}

start_pos = {}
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


def send(ser, msg):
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
                calibrate(ser)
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


def move(ser, ids, positions, speed=SPEED, acc=ACC):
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
    global grip_torque_low, grip_stop_pos
    if grip_torque_low and GRIPPER_ID in ids:
        send(ser, {"cmd": "torque_limit", "ids": [GRIPPER_ID], "limit": 1000})
        grip_torque_low = False
    if GRIPPER_ID in ids:
        grip_stop_pos = None
    print(f"moving {ids} -> {positions} (speed {speeds}, acc {accs})")
    send(ser, {"cmd": "move", "ids": ids, "pos": positions, "acc": accs, "speed": speeds})


def load_value(raw):
    # sign in bit 10
    mag = raw & 0x3FF
    return -mag if raw & 0x400 else mag


def grip_close(ser):
    global grip_torque_low, grip_stop_pos
    m = read_regs(ser, 56, 2, ids=[GRIPPER_ID])
    if not m or not m["ok"][0]:
        print(f"servo {GRIPPER_ID} did not reply: not moving")
        return False
    now_pos = signed_word(word(m["data"][0], 0))
    lo, hi = min(GRIP_OPEN, GRIP_CLOSED) - 200, max(GRIP_OPEN, GRIP_CLOSED) + 200
    if not lo <= now_pos <= hi:
        print(f"servo {GRIPPER_ID} reads {now_pos}, outside GRIP_OPEN..GRIP_CLOSED ({GRIP_OPEN}..{GRIP_CLOSED}): not moving.")
        print(f"  {now_pos} - 4096 = {now_pos - 4096}, {now_pos} + 4096 = {now_pos + 4096}: if one of those is where the "
              "gripper really is, the reading is a whole turn off (its range crosses the 0/4095 wrap).")
        return False
    move(ser, [GRIPPER_ID], [GRIP_CLOSED], speed=GRIP_SPEED, acc=ACC)
    start = time.monotonic()
    high_since = None
    high_loads = []
    pos = None
    while time.monotonic() - start < GRIP_TIMEOUT and not stop_event.is_set():
        m = read_regs(ser, 56, 6, timeout=0.5, ids=[GRIPPER_ID])   # 56-57 position, 58-59 speed, 60-61 load
        if not m or not m["ok"][0]:
            continue
        b = m["data"][0]
        pos, load = signed_word(word(b, 0)), load_value(word(b, 4))
        print(f"  pos {pos:5d}  load {load:5d}")
        now = time.monotonic()
        if abs(load) >= GRIP_LOAD:
            high_since = now if high_since is None else high_since
            high_loads.append(abs(load))
            if now - high_since >= GRIP_LOAD_TIME:
                hold = min(round(sum(high_loads) / len(high_loads)), GRIP_HOLD_MAX)
                print(f"gripped at {pos} (load {load}): squeezing with torque {hold}")
                send(ser, {"cmd": "torque_limit", "ids": [GRIPPER_ID], "limit": hold})
                grip_torque_low = True
                grip_stop_pos = pos
                return True
        else:
            high_since = None
            high_loads = []
        if abs(pos - GRIP_CLOSED) <= 15:
            print(f"reached GRIP_CLOSED: nothing gripped (stopped at {pos})")
            grip_stop_pos = pos
            return False
    print(f"no grip after {GRIP_TIMEOUT} s: holding where it is")
    if pos is not None:
        move(ser, [GRIPPER_ID], [pos], speed=GRIP_SPEED, acc=ACC)
        grip_stop_pos = pos   # after the move, which clears it
    return False


def first_n(value):
    return value[:len(ARM_IDS)] if isinstance(value, list) else [value] * len(ARM_IDS)


def is_branch(step):
    return isinstance(step, dict) and "if_slim" in step


def holds_slim_block():
    pos = grip_stop_pos
    slim = pos is not None and (pos >= SLIM_BLOCK_POS if GRIP_CLOSED > GRIP_OPEN else pos <= SLIM_BLOCK_POS)
    where = "gripper moved since its last grip" if pos is None else f"last grip stopped at {pos}"
    print(f"{'slim block' if slim else 'not a slim block'} ({where}, SLIM_BLOCK_POS {SLIM_BLOCK_POS})")
    return slim


def run(ser, step):
    if stop_event.is_set():
        return False
    if step is GRIP_UNTIL_HELD:
        if not grip_close(ser):
            print("nothing gripped: rest of the sequence skipped")
            return False
    elif is_branch(step):
        return run(ser, step["slim"] if holds_slim_block() else step["otherwise"])
    elif isinstance(step, dict):
        pos = first_n(step["pos"])
        if all(p is None for p in pos):
            print(f"this pose has no positions for the first {len(ARM_IDS)} servo(s): nothing moved")
            return
        move(ser, ARM_IDS, pos, first_n(step["speed"]), first_n(step["acc"]))
    elif isinstance(step, (int, float)):
        time.sleep(step)
    elif isinstance(step, list):
        for s in step:
            if run(ser, s) is False:
                return False
    else:
        raise TypeError(f"unknown step: {step!r}")
    return True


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


def uncapper_spin(ser, direction):
    ids = [UNCAPPER_ID]
    send(ser, {"cmd": "spin", "ids": ids, "speed": [0], "acc": [JOG_STOP_ACC]})   # speed 0 before the switch
    m = set_mode(ser, ids, 1)
    if not m or not m["ok"][0] or m["data"][0][0] != 1:
        print(f"servo {UNCAPPER_ID} did not switch to velocity mode: not spinning")
        leave_velocity_mode(ser, ids)
        return
    speed = direction * UNCAPPER_SPEED
    try:
        send(ser, {"cmd": "spin", "ids": ids, "speed": [speed], "acc": [UNCAPPER_ACC]})
        print(f"uncapper {UNCAPPER_ID} spinning {'clockwise' if direction > 0 else 'anticlockwise'} "
              f"(speed {speed}). Enter = stop")
        input()
    finally:
        print("uncapper: stopping")
        leave_velocity_mode(ser, ids)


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


def check(step, name):
    if step is GRIP_UNTIL_HELD:
        return
    if is_branch(step):
        check(step["slim"], f"{name} if_slim(slim=...)")
        check(step["otherwise"], f"{name} if_slim(otherwise=...)")
    elif isinstance(step, dict):
        for field in ("pos", "speed", "acc"):
            val = step[field]
            if isinstance(val, list) and len(val) < len(ARM_IDS):
                raise SystemExit(f"{name}: '{field}' has {len(val)} values, ARM_IDS has {len(ARM_IDS)}")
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
    print("keys: " + ", ".join(KEYS) + " = sequences, x = back to startup, r = read, t = teleop, l = limits/offsets, z = zero offsets, u = undo zeroing, k = built-in calibration (pose -> 2048), a = widen angle limits (until power-off), A = widen and SAVE, b = restore saved limits (permanent), g = velocity mode (i j k l, space = stop), f = position jog to the limit ends (i j k l, space = hold), d = dump registers 0-70 (read only), gc = close gripper until it grips, go = open gripper, uc / uac = spin the uncapper clockwise / anticlockwise (Enter = stop), q = quit")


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
        if key in ("x", "r", "t", "l", "z", "u", "k", "a", "A", "b", "g", "f", "d", "gc", "go", "uc", "uac", "q"):
            raise SystemExit(f"KEYS uses '{key}', which is a built-in key")
        check(seq, f"KEYS['{key}']")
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
    if not -3400 <= UNCAPPER_SPEED <= 3400 or not 0 <= UNCAPPER_ACC <= 254:
        raise SystemExit("UNCAPPER_SPEED must be -3400..3400, UNCAPPER_ACC 0..254")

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
            else:
                print(f"servo {sid} did not reply; x will skip it")
    print(f"startup position: {start_pos}")
    print_help()

    try:
        while not stop_event.is_set():
            key = input("> ").strip()
            if key == "q":
                break
            elif key in KEYS:
                run(ser, KEYS[key])
            elif key == "x":
                if start_pos:
                    move(ser, list(start_pos.keys()), list(start_pos.values()))
                else:
                    print("no startup position recorded")
            elif key == "g":
                velocity_mode(ser)
            elif key == "f":
                position_jog(ser)
            elif key == "r":
                read_positions(ser)
            elif key == "t":
                teleop(ser)
            elif key == "d":
                dump_regs(ser)
            elif key in ("uc", "uac"):
                uncapper_spin(ser, 1 if key == "uc" else -1)
            elif key == "gc":
                grip_close(ser)
            elif key == "go":
                move(ser, [GRIPPER_ID], [GRIP_OPEN], speed=GRIP_SPEED, acc=ACC)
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
                if key == "z":
                    zero_offsets(ser)
                elif key == "u":
                    clear_offsets(ser)
                else:
                    calibrate(ser)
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
